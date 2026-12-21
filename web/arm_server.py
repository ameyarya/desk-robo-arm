"""Robo Arm web app: drive the L-ONE arm's joints from a browser.

Run: .venv/bin/python web/arm_server.py
Then open http://robo-arm.local:8020/ from any device on the home Wi-Fi (advertised over mDNS),
or http://localhost:8020/ on this Mac. Other devices log in with the password in
web/.dashboard-password (created on first run, gitignored); this Mac needs no login. STOP works
without logging in. The page is web/arm.html.

- Owns the transmitter's USB port (the board plugged into the Mac) (the drive server of the rover project can't run at the same
  time) and finds the arm over the radio by name.
- Page requests only change what the arm should do; one worker thread does all the radio work,
  so the page never waits on the radio.
- Arm: the page holds a 3 s lease and renews it every second; when it lapses, or the page
  closes, everything stops and it disarms.
- Hold-to-move: while armed, the page renews each joint's hold (with its speed) every 150 ms;
  0.35 s after the last renewal that joint stops. The arm's own failsafe stops it 0.6 s after
  the radio goes quiet.
- Link: the worker pings the arm every second. One lost packet changes nothing; the arm counts
  as lost (and everything disarms) only after LOST_AFTER failed pings in a row.
"""
import argparse
import collections
import hashlib
import hmac
import json
import queue
import secrets
import socket
import subprocess
import sys
import threading
import time
import urllib.parse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT.parent))
from cyberbrick_bridge import ARM_ANGLE_LIMITS, ARM_JOINTS, Bridge, BridgeError, Robot  # noqa: E402

PAGE_FILE = ROOT / 'arm.html'
PASSWORD_FILE = ROOT / '.dashboard-password'
COOKIE = 'robo_arm_session'
LEASE_S = 3.0
HOLD_S = 0.35
MAX_SPEED = 80          # the page's speed settings go up to this; the server clamps to it too
SPEED_STEP = 5          # joystick speeds are rounded to this, so tiny wobbles don't flood the radio
PING_S = 1.0
PING_REPLY_S = 0.4
LOST_AFTER = 3          # failed pings in a row before the arm counts as lost
RECONNECT_S = 2.0
RETRY_S = 0.1           # after a stop-a-joint command the arm didn't ack, try again this soon
RENEW_S = 0.2           # re-send a moving joint's speed this often (the arm's failsafe is 0.6 s)
STOP_RETRY_S = 0.15     # re-send an unacknowledged STOP this often
ANGLE_TRIES = 5         # sends of a new gripper angle before giving up (each one also delays the arm's failsafe)
FAILSAFE_S = 0.6        # the arm firmware's failsafe (failsafe_ms in its cbb_config.json)
QUALITY_PINGS = 30      # signal quality is measured over this many pings
POOR_PCT = 80           # below this share of pings answered, the link counts as weak
PLACEMENT_TIP = 'Move the transmitter away from the Mac (USB extension cable).'
LOGIN_PAGE = '''<!doctype html><meta charset=utf-8><meta name=viewport content="width=device-width,initial-scale=1">
<title>Robo Arm</title><style>:root{color-scheme:dark}body{margin:0;min-height:100vh;display:grid;place-items:center;
background:#10151d;color:#edf2fa;font-family:system-ui;padding:16px}form{background:#19212d;border:1px solid #2c3748;
border-radius:12px;padding:20px;display:grid;gap:10px;width:min(320px,100%)}h1{font-size:20px;margin:0}
input,button{font:inherit;color:inherit;background:#101722;border:1px solid #40516b;border-radius:8px;padding:10px}
button{background:#277b58;border-color:#46a477;cursor:pointer}p{margin:0;font-size:12px;color:#ff8b80}</style>
<form method=post action=/login><h1>Robo Arm</h1><input type=password name=password placeholder=Password autofocus
autocomplete=current-password>{message}<button>Log in</button></form>'''


class Refused(Exception):
    """A request the arm's state doesn't allow (e.g. moving while disarmed)."""


def ping(bridge, mac, timeout=PING_REPLY_S):
    """Ask the robot for its hello. Returns its reply, or None (with why) if it didn't answer.

    A board that acks the packet but never replies is running other firmware (the stock
    CyberBrick firmware after a crash fallback).
    """
    def is_reply(ev):
        return ev.get('ev') == 'rx' and ev.get('from') == mac and ev['msg'].get('op') == 'ping'

    # A reply to the previous ping that came in after its wait ended still shows the receiver is
    # alive: count it rather than throw it away (slow replies were being reported as lost).
    late = None
    while True:
        try:
            ev = bridge.events.get_nowait()
        except queue.Empty:
            break
        if is_reply(ev):
            late = ev['msg']
    if not bridge.send(mac, {'op': 'ping'}):
        return None, 'no radio ack'
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        try:
            ev = bridge.events.get(timeout=max(0.0, end - time.monotonic()))
        except queue.Empty:
            break
        if is_reply(ev):
            return ev['msg'], None
    if late is not None:
        return late, None
    return None, 'acked but no reply'


class ArmControl:
    """Arm lease, per-joint holds and the radio link, independent of HTTP.

    Request methods (set_armed, hold, release, stop, status) only touch state under `lock` and
    return at once. `service()` (the worker thread) does every radio call. Tests drive
    tick()/service() by hand with a fake clock and fake radio.

    How motion stays safe:
    - While a joint should move, its speed command is re-sent every RENEW_S. Nothing else is
      sent to keep it alive (no keepalives), so the moment the page lets go, disarms, or this
      process dies, the arm's own failsafe stops it within its failsafe time.
    - A joint that should stop gets a 0 command, re-sent until the arm acknowledges it.
    - STOP (disarm, lease lapse, page STOP, link lost) is sent whatever the link looks like and
      re-sent every STOP_RETRY_S until the arm acknowledges it; it is sent again when a lost
      link comes back. Until then the page shows the arm as possibly still moving.

    `connect()` returns (bridge, robot, info) or raises; it is retried every RECONNECT_S.
    `pinger(bridge, mac)` returns (reply, why) as ping() does.
    """

    def __init__(self, connect, joints=ARM_JOINTS, clock=time.monotonic, pinger=ping, wall=time.time,
                 log=print, limits=ARM_ANGLE_LIMITS):
        self.connect = connect
        self.pinger = pinger
        self.joints = [j for j, (kind, _) in joints.items() if kind != 'angle']
        # positional joints (the gripper): set to an angle once, not held by renewals. A positional
        # servo holds its angle by itself; STOP leaves it limp (the arm firmware stops every servo).
        self.angle_joints = {j: tuple(limits.get(j, (0, 180))) for j, (kind, _) in joints.items() if kind == 'angle'}
        self.angle_want = {}     # joint -> angle the page asked for
        self.angle_sent = {}     # joint -> angle the arm acknowledged (absent: limp or unknown)
        self.angle_tries = {}    # joint -> sends of the wanted angle so far
        self.angle_next = {}     # joint -> when to retry it
        self.clock = clock
        self.wall = wall
        self.printer = log
        self.lock = threading.Lock()
        self.bridge = self.robot = None
        self.armed = False
        self.lease_until = 0.0
        self.holds = {}          # joint -> (speed, until): what the page asks for
        self.sent = {}           # joint -> last speed commanded (the arm may be doing this)
        self.renew_at = {}       # joint -> when to re-send its (non-zero) speed
        self.stop_pending = None  # reason, while a STOP waits for the arm's ack
        self.stop_attempts = 0
        self.stop_since = 0.0
        self.next_stop = 0.0
        self.link = {'state': 'connecting', 'bridge': False, 'mac': None, 'name': None, 'version': None,
                     'channel': None,
                     'misses': 0, 'why': None, 'health': None, 'rtt_ms': None, 'last_reply_s': None}
        self.last_reply = None
        self.error = None
        self.last = 'nothing yet'
        self.next_ping = 0.0
        self.next_connect = 0.0
        self.events = collections.deque(maxlen=60)
        self.pings = collections.deque(maxlen=QUALITY_PINGS)   # (acked, replied) per ping
        self.poor = False
        self._log('info', 'server started')

    # -- page requests (fast, never touch the radio) --------------------------

    def set_armed(self, armed, renew=False, who='page'):
        with self.lock:
            if armed:
                if self.link['state'] != 'ok':
                    raise Refused('cannot arm: ' + (self._link_problem() or 'the receiver is not connected'))
                if renew and not self.armed:
                    raise Refused('disarmed: ' + self.last)
                if self.stop_pending:
                    raise Refused('cannot arm yet: still waiting for the receiver to confirm the last STOP')
                if not self.armed:
                    self._log('info', f'armed by the {who}')
                    self.last = f'armed by the {who}'
                self.armed = True
                self.lease_until = self.clock() + LEASE_S
            elif self.armed:
                self._stop_locked(f'disarmed by the {who}')
            return self._status_locked()

    def hold(self, joint, speed):
        with self.lock:
            if joint not in self.joints:
                raise Refused(f'unknown joint {joint!r}')
            if not self.armed:
                raise Refused('not armed: press ARM first')
            speed = int(round(float(speed) / SPEED_STEP) * SPEED_STEP)
            speed = max(-MAX_SPEED, min(MAX_SPEED, speed))
            if speed:
                self.holds[joint] = (speed, self.clock() + HOLD_S)
            else:
                self.holds.pop(joint, None)
            return self._status_locked()

    def release(self, joint):
        with self.lock:
            self.holds.pop(joint, None)
            return self._status_locked()

    def set_angle(self, joint, angle):
        """Move a positional joint (the gripper) to `angle` degrees, clamped to its limits."""
        with self.lock:
            if joint not in self.angle_joints:
                raise Refused(f'unknown joint {joint!r}')
            if not self.armed:
                raise Refused('not armed: press ARM first')
            lo, hi = self.angle_joints[joint]
            angle = max(lo, min(hi, int(round(float(angle)))))
            if self.angle_want.get(joint) != angle:
                self.angle_want[joint] = angle
                self.angle_tries[joint] = 0
                self.angle_next[joint] = 0.0
            return self._status_locked()

    def stop(self, reason='STOP pressed'):
        with self.lock:
            self._stop_locked(reason)
            return self._status_locked()

    def status(self):
        with self.lock:
            return self._status_locked()

    # -- worker ----------------------------------------------------------------

    def tick(self):
        """Expire the lease and holds (state only)."""
        with self.lock:
            now = self.clock()
            if self.armed and now > self.lease_until:
                self._stop_locked('lease lapsed: the page stopped renewing it (closed, asleep, or lost '
                                  'its connection)')
            for joint, (_, until) in list(self.holds.items()):
                if now > until:
                    del self.holds[joint]

    def service(self):
        """All radio work: connect, ping, STOP and the joint speeds."""
        now = self.clock()
        if self.robot is None:
            if now >= self.next_connect:
                self.next_connect = now + RECONNECT_S
                self._connect()
            return
        if self.stop_pending:
            if now >= self.next_stop:
                self._send_stop(now)
        else:
            with self.lock:
                want = {j: s for j, (s, _) in self.holds.items()} if self.armed else {}
            for joint in self.joints:
                self._drive(joint, want.get(joint, 0), now)
            for joint in self.angle_joints:
                self._place(joint, now)
        if now >= self.next_ping:
            self.next_ping = now + PING_S
            self._ping()

    def run(self):
        while True:
            try:
                self.tick()
                self.service()
            except Exception as error:   # keep the watchdog alive whatever happens
                with self.lock:
                    self.error = f'internal error in the control loop: {error!r}'
                    self._log('error', self.error)
            time.sleep(0.03)

    # -- internals -----------------------------------------------------------

    def _send(self, msg):
        """One radio send. True if the arm acknowledged it."""
        try:
            return bool(self.bridge.send(self.robot.mac, msg))
        except Exception as error:
            with self.lock:
                self.error = f'transmitter error: {error}'
            return False

    def _drive(self, joint, speed, now):
        last = self.sent.get(joint, 0)
        if speed == last and (not speed or now < self.renew_at.get(joint, 0)):
            return
        acked = self._send(self.robot.command(joint, speed))
        with self.lock:
            if speed:
                # sent either way: the arm may have heard it even without an ack
                self.sent[joint] = speed
                self.renew_at[joint] = now + RENEW_S
                if speed != last:
                    self._log('info', f'{joint} {"starts" if not last else "changes to"} {speed:+d}%')
            elif acked:
                self.sent.pop(joint, None)
                self._log('info', f'{joint} stopped')
            else:
                self.renew_at[joint] = now + RETRY_S   # retry the 0 shortly
            if not acked and self.link['state'] == 'ok':
                self.error = f'{joint}: no ack, retrying'
            elif acked and self.error and self.error.startswith(joint + ':'):
                self.error = None

    def _place(self, joint, now):
        """Send a positional joint's new angle until the arm acks it, at most ANGLE_TRIES times."""
        with self.lock:
            angle = self.angle_want.get(joint)
            if (not self.armed or angle is None or angle == self.angle_sent.get(joint)
                    or self.angle_tries.get(joint, 0) >= ANGLE_TRIES or now < self.angle_next.get(joint, 0)):
                return
            self.angle_tries[joint] = self.angle_tries.get(joint, 0) + 1
        acked = self._send(self.robot.command(joint, angle))
        with self.lock:
            if self.angle_want.get(joint) != angle:
                return   # the page asked for another angle meanwhile; that one goes next
            if acked:
                self.angle_sent[joint] = angle
                self._log('info', f'{joint} to {angle}°')
                if self.error and self.error.startswith(joint + ':'):
                    self.error = None
            elif self.angle_tries[joint] >= ANGLE_TRIES:
                self.error = f'{joint}: the arm did not confirm {angle}°; move it again to retry'
                self._log('warn', self.error)
            else:
                self.angle_next[joint] = now + RETRY_S

    def _send_stop(self, now):
        self.stop_attempts += 1
        acked = self._send({'op': 'stop'})
        with self.lock:
            if acked:
                took = now - self.stop_since
                self._log('info', 'STOP confirmed' + (f' ({self.stop_attempts} tries)' if self.stop_attempts > 1 else ''))
                self.stop_pending = None
                self.sent.clear()
                self.renew_at.clear()
                if self.error and self.error.startswith('STOP'):
                    self.error = None
            else:
                self.next_stop = now + (STOP_RETRY_S if self.stop_attempts < 15 else 1.0)
                if self.stop_attempts in (1, 5) or self.stop_attempts % 25 == 0:
                    self._log('warn', 'STOP not confirmed yet, retrying')
                if self.link['state'] == 'ok':
                    self.error = 'STOP sent, waiting for confirmation'

    def _connect(self):
        try:
            bridge, robot, info = self.connect()
        except Exception as error:
            with self.lock:
                bridge_ok = isinstance(error, BridgeError)
                why = str(error)
                if why != self.link['why']:
                    self._log('warn', why)
                self.link.update(state='connecting', why=why, bridge=bridge_ok)
                self.error = None
            return
        with self.lock:
            self.bridge, self.robot = bridge, robot
            self.link.update(state='ok', bridge=True, misses=0, why=None, **info)
            self.last_reply = self.clock()
            self.error = None
            while CHANNEL_NOTES:
                self._log('warn', CHANNEL_NOTES.pop(0))
            self._log('info', f"receiver connected (firmware {info.get('version')}"
                              + (f", channel {info.get('channel')})" if info.get('channel') else ')'))
            # whatever it was doing before this server started, make sure it is stopped
            self._stop_locked('server connected to the arm', quiet=True)

    def _ping(self):
        t = time.monotonic()
        try:
            reply, why = self.pinger(self.bridge, self.robot.mac)
        except Exception as error:   # the bridge itself failed (unplugged?)
            reply, why = None, f'transmitter error: {error}'
        with self.lock:
            now = self.clock()
            self.pings.append((reply is not None or why == 'acked but no reply', reply is not None))
            self._quality_locked()
            if reply is not None:
                was = self.link['state']
                old = self.link.get('health') or {}
                health = {k: reply.get(k) for k in ('up_s', 'errors', 'failsafe', 'last_error', 'crash', 'mem',
                                                    'boot', 'loop_max_ms', 'radio_resets')}
                self.link.update(state='ok', misses=0, why=None, version=reply.get('version'),
                                 channel=reply.get('channel', self.link.get('channel')),
                                 rtt_ms=round((time.monotonic() - t) * 1000), health=health)
                self.last_reply = now
                if was != 'ok':
                    restarted = old.get('up_s') is not None and (health.get('up_s') or 0) < old['up_s']
                    self._log('info', 'receiver back' + (' (it had restarted)' if restarted else ''))
                    self._stop_locked('link came back', quiet=True)   # make sure it is stopped
                if old.get('up_s') is not None and (health.get('up_s') or 0) < old['up_s']:
                    why = {'wdt': ' (watchdog)', 'pwron': ' (power cycle)', 'soft': ' (software reset)',
                           'hard': ' (hard reset)'}.get(health.get('boot'), '')
                    self._log('warn', f'receiver restarted{why}')
                if (health.get('radio_resets') or 0) > (old.get('radio_resets') or 0):
                    self._log('warn', 'receiver reset its radio')
                if (health.get('loop_max_ms') or 0) > 500:
                    self._log('warn', f"receiver loop stalled {health['loop_max_ms']} ms")
                if (health.get('failsafe') or 0) > (old.get('failsafe') or 0) and old:
                    self._log('warn', 'receiver failsafe stopped the arm')
                    self._forget_angles_locked()   # its failsafe stops every servo, the gripper too
                if (health.get('errors') or 0) > (old.get('errors') or 0) and old:
                    self._log('warn', f'receiver error: {health.get("last_error")}')
                if health.get('crash') and health.get('crash') != old.get('crash'):
                    self._log('error', f'receiver crashed earlier: {health["crash"]}')
                if self.error and self.error.startswith('receiver '):
                    self.error = None
                return
            self.link['misses'] += 1
            self.link['why'] = why
            if self.link['misses'] >= LOST_AFTER and self.link['state'] == 'ok':
                self.link['state'] = 'silent' if why == 'acked but no reply' else 'lost'
                self._log('error', self._link_problem())
                if self.armed or self.holds or self.sent:
                    self._stop_locked('receiver lost')
            if why.startswith('transmitter'):
                self.link['bridge'] = False
                if self.link['misses'] >= LOST_AFTER:
                    self._drop_bridge_locked()

    def _quality(self):
        n = len(self.pings)
        if not n:
            return None
        return {'pings': n, 'acked_pct': round(100 * sum(a for a, _ in self.pings) / n),
                'replied_pct': round(100 * sum(r for _, r in self.pings) / n)}

    def _quality_locked(self):
        q = self._quality()
        if not q or q['pings'] < 10:
            return
        poor = q['replied_pct'] < POOR_PCT
        if poor and not self.poor:
            self._log('warn', f"weak signal: {q['replied_pct']}% of pings answered. " + PLACEMENT_TIP)
        elif self.poor and q['replied_pct'] >= POOR_PCT + 10:
            self._log('info', 'signal good again')
        self.poor = poor if poor or q['replied_pct'] >= POOR_PCT + 10 else self.poor

    def _drop_bridge_locked(self):
        """Forget a failed transmitter (unplugged, or its port died) so the worker reopens it."""
        self._log('error', 'transmitter disconnected (USB); reconnecting')
        self.robot = self.bridge = None
        self.armed = False
        self.holds.clear()
        self.sent.clear()
        self._forget_angles_locked()
        self.stop_pending = None
        self.link.update(state='connecting', bridge=False, why='transmitter disconnected (USB); reconnecting')
        reset = getattr(self.connect, 'reset', None)
        if reset:
            try:
                reset()
            except Exception:
                pass

    def _quality_text(self):
        q = self._quality()
        if not q:
            return ''
        return f"Signal over the last {q['pings']} pings: {q['acked_pct']}% acknowledged, {q['replied_pct']}% answered. "

    def _ago(self):
        if self.last_reply is None:
            return 'no reply yet'
        return f'last reply {self.clock() - self.last_reply:.0f} s ago'

    def _link_problem(self):
        state = self.link['state']
        if state == 'silent':
            return 'receiver not replying; moving is blocked until it does'
        if state == 'lost':
            return 'receiver not responding: switched off or out of range'
        if state == 'connecting':
            return self.link['why'] or 'looking for the transmitter and the receiver'
        return None

    def _stop_locked(self, reason, quiet=False):
        was_armed = self.armed
        self.armed = False
        self.holds.clear()
        self._forget_angles_locked()   # the arm's STOP leaves its servos limp
        if not self.stop_pending:
            self.stop_attempts = 0
            self.stop_since = self.clock()
        self.stop_pending = reason
        self.next_stop = 0.0
        if not quiet or was_armed:
            self.last = reason
            self._log('warn' if reason.startswith(('receiver lost', 'lease')) else 'info',
                      f'STOP: {reason}')

    def _forget_angles_locked(self):
        self.angle_want.clear()
        self.angle_sent.clear()
        self.angle_tries.clear()
        self.angle_next.clear()

    def _log(self, level, msg):
        entry = {'t': time.strftime('%H:%M:%S', time.localtime(self.wall())), 'level': level, 'msg': msg}
        self.events.append(entry)
        try:
            self.printer(f"{time.strftime('%Y-%m-%d %H:%M:%S', time.localtime(self.wall()))} "
                         f"{level.upper():5} {msg}", flush=True)
        except Exception:
            pass

    def _status_locked(self):
        link = dict(self.link)
        link['last_reply_s'] = None if self.last_reply is None else round(self.clock() - self.last_reply, 1)
        link['quality'] = self._quality()
        link['poor'] = self.poor
        moving = {j: s for j, s in self.sent.items() if s}
        return {'armed': self.armed, 'joints': self.joints,
                'running': moving,               # what the arm may be doing right now
                'wanted': {j: s for j, (s, _) in self.holds.items()},
                'stopping': self.stop_pending, 'stop_attempts': self.stop_attempts if self.stop_pending else 0,
                'link': link, 'problem': self._link_problem(), 'error': self.error, 'last': self.last,
                'events': list(self.events)[-25:], 'max_speed': MAX_SPEED,
                'angle_joints': {j: list(lim) for j, lim in self.angle_joints.items()},
                'angles': dict(self.angle_sent),          # what positional joints hold (absent: limp)
                'angles_wanted': dict(self.angle_want)}


ARM_MAC_FILE = ROOT / '.arm-mac'   # the arm's radio MAC from the last time it was found (gitignored)


def _remembered_mac():
    try:
        return ARM_MAC_FILE.read_text().strip() or None
    except OSError:
        return None


def _remember_mac(mac):
    try:
        if _remembered_mac() != mac:
            ARM_MAC_FILE.write_text(mac + '\n')
    except OSError:
        pass


def _search_channels(bridge, mac):
    """The receiver isn't on the transmitter's channel: look for it on every channel (1-13) and
    move the transmitter to wherever it answers. Needs transmitter firmware 0.2.3+."""
    try:
        here = bridge.ping().get('channel')
    except Exception:
        return {}
    if here is None:
        return {}   # older transmitter firmware: can't change channel at runtime
    # its own channel first (a ping or two is often lost), then the rest
    for ch in [here, here] + [c for c in range(1, 14) if c != here]:
        try:
            bridge.set_channel(ch)
        except Exception:
            return {}
        reply, _ = ping(bridge, mac, timeout=0.3)
        if reply is not None:
            # Neighbouring channels overlap, so a receiver on 11 can be heard from 12. Go to the
            # channel the receiver says it is on, not the one that happened to hear it.
            told = reply.get('channel')
            if isinstance(told, int) and 1 <= told <= 13 and told != ch:
                try:
                    bridge.set_channel(told)
                    ch = told
                except Exception:
                    pass
            if ch != here:
                CHANNEL_NOTES.append(f'receiver found on channel {ch} (transmitter was on {here})')
            return {mac: reply}
    try:
        bridge.set_channel(here)   # not found anywhere: back where it began
    except Exception:
        pass
    return {}


CHANNEL_NOTES = []   # channel searches that found the receiver elsewhere, for the event log


def make_connect(port, name, mac):
    """Open the transmitter once, then find the receiver by MAC or by name over the radio."""
    state = {'bridge': None}

    def connect():
        if state['bridge'] is None:
            try:
                state['bridge'] = Bridge(port, avoid=[mac or _remembered_mac()])  # never open the arm's own board
            except Exception as error:
                raise OSError('transmitter not found on USB') from None
        bridge = state['bridge']
        try:
            # a direct ping is retried by the radio, a broadcast scan is not: try the arm we
            # found last time first
            known = mac or _remembered_mac()
            found = {}
            if known:
                reply, _ = ping(bridge, known, timeout=0.5)
                if reply is not None:
                    found = {known: reply}
            if not found:
                found = bridge.scan(1.0)
            if not found and known:
                found = _search_channels(bridge, known)
        except (BridgeError, OSError, ValueError) as error:
            # the USB connection died (unplugged, or the board reset): reopen it next time
            reset()
            raise OSError('transmitter USB error; reconnecting') from None
        for robot_mac, info in found.items():
            if (mac and robot_mac == mac) or (not mac and info.get('name') == name):
                if info.get('version') == 'loader':
                    raise BridgeError(f'{robot_mac} is still running the install loader; run tools/finish_install.py')
                robot = Robot(bridge, robot_mac, keepalive=False)
                _remember_mac(robot_mac)
                return bridge, robot, {'mac': robot_mac, 'name': info.get('name'), 'version': info.get('version'),
                                       'channel': info.get('channel')}
        raise BridgeError('receiver not found: is the arm switched on?')

    def reset():
        bridge, state['bridge'] = state['bridge'], None
        if bridge is not None:
            try:
                bridge.close()
            except Exception:
                pass

    connect.reset = reset
    return connect


def dashboard_password():
    """The LAN login password: web/.dashboard-password, created with a random one if missing."""
    if not PASSWORD_FILE.exists():
        PASSWORD_FILE.write_text(secrets.token_urlsafe(9) + '\n')
        PASSWORD_FILE.chmod(0o600)
    return PASSWORD_FILE.read_text().strip()


def session_token(password):
    # Stateless: stays valid across restarts until the password changes.
    return hmac.new(password.encode(), b'robo-arm-session', hashlib.sha256).hexdigest()


class QuietServer(ThreadingHTTPServer):
    """Browsers drop poll connections mid-request all the time; don't print tracebacks for that."""
    daemon_threads = True

    def handle_error(self, request, client_address):
        if not isinstance(sys.exc_info()[1], (ConnectionResetError, BrokenPipeError)):
            super().handle_error(request, client_address)


def make_handler(control, password, local=('127.0.0.1', '::1'), sim=None):
    token = session_token(password)

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def authorized(self):
            if self.client_address[0] in local:
                return True
            for part in self.headers.get('Cookie', '').split(';'):
                name, _, value = part.strip().partition('=')
                if name == COOKIE and hmac.compare_digest(value, token):
                    return True
            return False

        def login(self):
            size = int(self.headers.get('Content-Length', 0))
            fields = urllib.parse.parse_qs(self.rfile.read(size).decode(errors='replace'))
            if hmac.compare_digest(fields.get('password', [''])[0].encode(), password.encode()):
                self.send_response(303)
                self.send_header('Location', '/')
                self.send_header('Set-Cookie', f'{COOKIE}={token}; Path=/; Max-Age=2592000; HttpOnly; SameSite=Strict')
                self.send_header('Content-Length', '0')
                self.end_headers()
                return
            time.sleep(1)  # slow down guessing
            self.reply(401, LOGIN_PAGE.replace('{message}', '<p>Wrong password</p>').encode(), 'text/html; charset=utf-8')

        def reply(self, status, body, content_type='application/json'):
            if not isinstance(body, bytes):
                body = json.dumps(body).encode()
            self.send_response(status)
            self.send_header('Content-Type', content_type)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)

        def body(self):
            size = int(self.headers.get('Content-Length', 0))
            raw = self.rfile.read(size) if size else b''
            try:
                return json.loads(raw or b'{}')
            except ValueError:
                return {}

        def do_GET(self):
            path = self.path.split('?')[0]
            if not self.authorized():
                return self.reply(200, LOGIN_PAGE.replace('{message}', '').encode(), 'text/html; charset=utf-8')
            if path == '/':
                return self.reply(200, PAGE_FILE.read_bytes(), 'text/html; charset=utf-8')
            if path == '/status':
                return self.reply(200, control.status())
            self.reply(404, {'error': 'not found'})

        def do_POST(self):
            if self.path == '/login':
                return self.login()
            if self.path == '/stop':   # anyone may STOP
                return self.reply(200, control.stop(str(self.body().get('from', 'STOP'))[:60]))
            if not self.authorized():
                return self.reply(401, {'error': 'log in first'})
            body = self.body()
            if self.path == '/sim' and sim is not None:   # --simulate only: break the simulated radio
                for key in ('mode', 'drop', 'ack_loss'):
                    if key in body:
                        setattr(sim, key, body[key])
                return self.reply(200, {'mode': sim.mode, 'drop': sim.drop, 'ack_loss': sim.ack_loss,
                                        'arm_moving': {f'{k[0]}{k[1]}': v for k, v in sim.arm_moving().items()}})
            try:
                if self.path == '/arm':
                    return self.reply(200, control.set_armed(bool(body.get('armed')), bool(body.get('renew'))))
                if self.path == '/hold':
                    return self.reply(200, control.hold(body.get('joint'), body.get('speed', 0)))
                if self.path == '/release':
                    return self.reply(200, control.release(body.get('joint')))
                if self.path == '/angle':
                    return self.reply(200, control.set_angle(body.get('joint'), body.get('angle', 0)))
            except Refused as error:
                return self.reply(409, {'error': str(error), 'status': control.status()})
            except (ValueError, TypeError) as error:
                return self.reply(400, {'error': str(error)})
            self.reply(404, {'error': 'not found'})

    return Handler


def lan_ip():
    """This Mac's address on the home network (no packets are sent)."""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.connect(('192.168.1.1', 80))
        return s.getsockname()[0]


def advertise(name, port, ip):
    """Publish <name>.local -> ip (and an _http._tcp service) over mDNS for this process's life."""
    return subprocess.Popen(['dns-sd', '-P', 'Robo Arm', '_http._tcp', 'local', str(port), f'{name}.local', ip],
                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--port', type=int, default=8020)
    parser.add_argument('--bind', default='0.0.0.0', help='listen address (127.0.0.1 = this Mac only)')
    parser.add_argument('--name', default='robo-arm', help='mDNS name: http://<name>.local:<port>/')
    parser.add_argument('--usb', help="the transmitter's serial port (default: find it)")
    parser.add_argument('--robot', default='arm', help="the arm's name on the radio (cbb_config.json)")
    parser.add_argument('--mac', help="the arm's radio MAC, instead of finding it by name")
    parser.add_argument('--simulate', action='store_true', help='no hardware: a simulated arm (for trying the page)')
    args = parser.parse_args()

    sim = None
    if args.simulate:
        from sim import sim_connect
        connect = sim_connect()
        sim = connect.bridge
    else:
        connect = make_connect(args.usb, args.robot, args.mac)
    control = ArmControl(connect)
    threading.Thread(target=control.run, daemon=True).start()
    server = QuietServer((args.bind, args.port), make_handler(control, dashboard_password(), sim=sim))
    mdns = None
    if args.bind not in ('127.0.0.1', 'localhost'):
        ip = lan_ip()
        mdns = advertise(args.name, args.port, ip)
        print(f'Robo Arm on http://{args.name}.local:{args.port}/ ({ip}) and http://localhost:{args.port}/'
              f'  (LAN login password in web/{PASSWORD_FILE.name})', flush=True)
    else:
        print(f'Robo Arm on http://localhost:{args.port}/' + ('  (SIMULATED arm)' if args.simulate else ''), flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        control.stop('server stopped')
        control.service()   # send the stop before exiting
        if mdns:
            mdns.terminate()


if __name__ == '__main__':
    main()
