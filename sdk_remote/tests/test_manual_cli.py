#!/usr/bin/env python3
"""Offline regression of the real main/Console/Terminal through a pseudo-terminal.

Run: python3 -m unittest discover -s tests -p test_manual_cli.py -v
Set ROBOT_SDK_INCLUDE to the directory containing robot_sdk/sdk_client.hpp if
the official headers are stored elsewhere. The vendor library is never linked.
Set D1MANUAL_TEST_SOURCE to a saved manual_control.cpp for before/after checks.
"""

import errno
import fcntl
import json
import os
from pathlib import Path
import pty
import resource
import select
import signal
import subprocess
import tempfile
import termios
import time
import unittest


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_INCLUDE = Path(
    "/home/dndx/d1max/platform/sdk/"
    "highlevel_sdk_v0.1.0_charging_v2/ubuntu22.04/"
    "RobotSDK-0.1.0-charging_v2-x86_64/include"
)
MODE_PROMPT = "这里只选模式"
POSTURE_PROMPT = "姿态：1 站立"
MAIN_PROMPT = "I 状态  空格停止"
MOVE_PROMPT = "E 急停  +/- 调整幅值"


def nonzero(entry):
    return entry["event"] == "Move" and any(
        entry[key] != 0 for key in ("lateral", "forward", "yaw")
    )


def child_terminal():
    # Give this fake CLI its own controlling PTY so Ctrl+C/Ctrl+Z take the
    # same kernel terminal path as an interactive invocation. Never dump core.
    resource.setrlimit(resource.RLIMIT_CORE, (0, 0))
    os.setsid()
    fcntl.ioctl(0, termios.TIOCSCTTY, 0)
    os.tcsetpgrp(0, os.getpgrp())


class ConsoleSession:
    def __init__(self, binary, **settings):
        self.directory = tempfile.TemporaryDirectory(prefix="d1manual-cli-case-")
        directory = Path(self.directory.name)
        self.log_path = directory / "sdk.jsonl"
        self.master, slave = pty.openpty()
        read_fd, self.inject_fd = os.pipe()
        environment = dict(os.environ)
        environment.update(
            D1MANUAL_FAKE_LOG=str(self.log_path),
            D1MANUAL_FAKE_LOCK=str(directory / "session.lock"),
            D1MANUAL_FAKE_CONTROL_FD=str(read_fd),
        )
        environment.update({f"D1MANUAL_FAKE_{key}": str(value) for key, value in settings.items()})
        self.process = subprocess.Popen(
            [str(binary), "--ip", "offline.invalid", "--transition-timeout", "3"],
            stdin=slave,
            stdout=slave,
            stderr=slave,
            env=environment,
            pass_fds=(read_fd,),
            preexec_fn=child_terminal,
        )
        os.close(slave)
        os.close(read_fd)
        self.output = b""
        self.cursor = 0

    def pump(self, seconds=0):
        deadline = time.monotonic() + seconds
        while True:
            readable, _, _ = select.select([self.master], [], [], max(0, deadline - time.monotonic()))
            if not readable:
                return
            try:
                chunk = os.read(self.master, 65536)
            except OSError as error:
                if error.errno == errno.EIO:
                    return
                raise
            if not chunk:
                return
            self.output += chunk
            if time.monotonic() >= deadline:
                return

    def wait_text(self, text, timeout=3):
        token = text.encode()
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            position = self.output.find(token, self.cursor)
            if position >= 0:
                self.cursor = position + len(token)
                return
            self.pump(min(.05, max(0, deadline - time.monotonic())))
            if self.process.poll() is not None:
                break
        raise AssertionError(f"Did not see {text!r}:\n{self.output.decode(errors='replace')}")

    def send(self, keys):
        os.write(self.master, keys.encode() if isinstance(keys, str) else keys)

    def paste(self, content):
        self.send(b"\x1b[200~" + content.encode() + b"\x1b[201~")

    def inject(self, line):
        os.write(self.inject_fd, (line + "\n").encode())

    def events(self):
        if not self.log_path.exists():
            return []
        # The fixture flushes each record; an unfinished last record is ignored.
        lines = self.log_path.read_text().splitlines()
        entries = []
        for line in lines:
            try:
                entries.append(json.loads(line))
            except json.JSONDecodeError:
                pass
        return entries

    def wait_event(self, predicate, start=0, timeout=3):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            entries = self.events()
            for index in range(start, len(entries)):
                if predicate(entries[index]):
                    return index, entries[index]
            self.pump(.01)
        raise AssertionError(f"Missing SDK event after {start}: {self.events()}\n{self.output.decode(errors='replace')}")

    def choose(self, mode="1", posture="1"):
        self.wait_text(MODE_PROMPT)
        self.send(mode)
        self.wait_text(POSTURE_PROMPT)
        self.send(posture)
        self.wait_text(MAIN_PROMPT)

    def enter_move(self):
        self.send("V")
        self.wait_text(MOVE_PROMPT)

    def exit(self):
        self.send("X")
        self.process.wait(timeout=4)
        self.pump(.01)
        if self.process.returncode != 0:
            raise AssertionError(self.output.decode(errors="replace"))

    def close(self):
        # Only this fixture-owned fake process may be stopped.
        if self.process.poll() is None:
            self.process.send_signal(signal.SIGCONT)
            self.send("X")
            try:
                self.process.wait(timeout=2)
            except subprocess.TimeoutExpired:
                self.process.terminate()
                self.process.wait(timeout=2)
        os.close(self.master)
        os.close(self.inject_fd)
        self.directory.cleanup()


class ManualCLI(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        include = Path(os.environ.get("ROBOT_SDK_INCLUDE", DEFAULT_INCLUDE))
        if not (include / "robot_sdk/sdk_client.hpp").is_file():
            raise RuntimeError("Set ROBOT_SDK_INCLUDE to the official SDK include directory")
        cls.build_directory = tempfile.TemporaryDirectory(prefix="d1manual-cli-build-")
        cls.binary = Path(cls.build_directory.name) / "manual_control_fake"
        command = [
            "g++", "-std=c++17", "-O1", "-Wall", "-Wextra", "-pthread",
            "-Wno-unused-parameter", f"-I{include}",
            os.environ.get("D1MANUAL_TEST_SOURCE", str(ROOT / "src/manual_control.cpp")),
            str(ROOT / "tests/test_fake_sdk.cpp"),
            "-Wl,--wrap=open", "-o", str(cls.binary),
        ]
        subprocess.run(command, check=True, capture_output=True, text=True)
        # A shared vendor SDK dependency would make this test unsafe to run.
        dependencies = subprocess.run(["ldd", str(cls.binary)], check=True, capture_output=True, text=True).stdout
        if "robot_sdk" in dependencies.lower() or "robotsdk" in dependencies.lower():
            raise RuntimeError(f"Test binary links a vendor SDK:\n{dependencies}")

    @classmethod
    def tearDownClass(cls):
        cls.build_directory.cleanup()

    def session(self, **settings):
        console = ConsoleSession(self.binary, **settings)
        self.addCleanup(console.close)
        return console

    def test_mode_choice_is_local_and_no_idle_exit_move(self):
        console = self.session()
        console.wait_text(MODE_PROMPT)
        console.send("3")
        console.wait_text(POSTURE_PROMPT)
        console.pump(.2)
        self.assertFalse(any(e["event"] in {"SetMode", "StandUp", "Move"} for e in console.events()))
        console.send("0")
        console.wait_text(MAIN_PROMPT)
        console.exit()
        events = console.events()
        self.assertFalse(any(e["event"] in {"SetMode", "StandUp", "Move"} for e in events))
        self.assertEqual(sum(e["event"] == "TakeControl" for e in events), 1)
        self.assertEqual(sum(e["event"] == "ReleaseControl" for e in events), 1)
        self.assertEqual(events[0]["auto_reconnect"], 0)

    def test_lie_and_crawl_do_not_apply_draft_or_stand(self):
        for posture, command in (("2", "LieDown"), ("3", "Crawl"), ("4", "Locked")):
            with self.subTest(posture=posture):
                console = self.session(MOTION=5)
                console.choose("3", posture)
                console.exit()
                events = console.events()
                self.assertTrue(any(e["event"] == command for e in events))
                self.assertFalse(any(e["event"] in {"SetMode", "StandUp", "Move"} for e in events))

    def test_stand_applies_mode_and_waits_for_stable_state(self):
        console = self.session(FINISH_MS=-1)
        console.wait_text(MODE_PROMPT)
        console.send("3")
        console.wait_text(POSTURE_PROMPT)
        console.send("1")
        console.wait_text("等待机器人确认状态")
        console.wait_event(lambda e: e["event"] == "State" and e["mode"] == 3 and e["motion"] == 1)
        console.pump(.3)
        self.assertNotIn(MAIN_PROMPT.encode(), console.output[console.cursor:])
        self.assertNotIn("已上报目标状态".encode(), console.output[console.cursor:])
        self.assertEqual(sum(e["event"] == "SetMode" for e in console.events()), 1)
        self.assertFalse(any(e["event"] == "StandUp" for e in console.events()))
        console.inject("STATE 3 7 2")
        console.wait_text("已上报目标状态")
        console.wait_text(MAIN_PROMPT)
        console.exit()

    def test_stand_same_mode_uses_stand_up_and_waits(self):
        console = self.session(FINISH_MS=-1)
        console.wait_text(MODE_PROMPT)
        console.send("1")
        console.wait_text(POSTURE_PROMPT)
        console.send("1")
        console.wait_text("等待机器人确认状态")
        console.pump(.2)
        self.assertNotIn(MAIN_PROMPT.encode(), console.output[console.cursor:])
        self.assertEqual(sum(e["event"] == "StandUp" for e in console.events()), 1)
        self.assertFalse(any(e["event"] == "SetMode" for e in console.events()))
        console.inject("STATE 1 5 2")
        console.wait_text(MAIN_PROMPT)
        console.exit()

    def test_in_place_mode_does_not_move(self):
        console = self.session()
        console.choose("2", "1")
        console.send("V")
        console.wait_text("原地模式不支持 Move")
        console.wait_text(MAIN_PROMPT)
        console.send("WASDJL")
        console.pump(.2)
        console.exit()
        self.assertFalse(any(e["event"] == "Move" for e in console.events()))

    def test_move_directions_space_q_and_exit_stop_and_release(self):
        console = self.session()
        console.choose()
        console.enter_move()
        for key, expected in (("W", (0, .1, 0)), ("S", (0, -.1, 0)),
                              ("A", (.1, 0, 0)), ("D", (-.1, 0, 0)),
                              ("J", (0, 0, .1)), ("L", (0, 0, -.1))):
            with self.subTest(key=key):
                start = len(console.events())
                console.send(key)
                _, move = console.wait_event(nonzero, start)
                for actual, wanted in zip((move["lateral"], move["forward"], move["yaw"]), expected):
                    self.assertAlmostEqual(actual, wanted, places=6)
                stop_start = len(console.events())
                console.send(" ")
                console.wait_event(lambda e: e["event"] == "Move" and not nonzero(e), stop_start)
        start = len(console.events())
        console.send("W")
        console.wait_event(nonzero, start)
        stop_start = len(console.events())
        console.send("Q")
        console.wait_text(MAIN_PROMPT)
        self.assertTrue(any(e["event"] == "Move" and not nonzero(e) for e in console.events()[stop_start:]))
        console.enter_move()
        start = len(console.events())
        console.send("L")
        console.wait_event(nonzero, start)
        console.exit()
        events = console.events()
        release = next(i for i, e in enumerate(events) if e["event"] == "ReleaseControl")
        moves = [e for e in events[:release] if e["event"] == "Move"]
        self.assertFalse(nonzero(moves[-1]))
        self.assertTrue(any(e["event"] == "Disconnect" for e in events[release + 1:]))

    def test_arrow_escapes_do_not_trigger_direction_and_intent_expires(self):
        console = self.session()
        console.choose()
        console.enter_move()
        start = len(console.events())
        console.send(b"\x1b[A\x1b[B\x1b[C\x1b[D\x1bOA\x1bOD\x1b[1;5D")
        console.pump(.4)
        self.assertFalse(any(nonzero(e) for e in console.events()[start:]))
        start = len(console.events())
        console.send("w")
        _, first = console.wait_event(nonzero, start)
        _, stop = console.wait_event(lambda e: e["event"] == "Move" and not nonzero(e), start)
        self.assertLess(stop["time"] - first["time"], .4)
        after_stop = len(console.events())
        console.pump(.4)
        self.assertFalse(any(nonzero(e) for e in console.events()[after_stop:]))
        console.exit()

    def test_control_loss_never_revives_old_key(self):
        console = self.session()
        console.choose()
        console.enter_move()
        start = len(console.events())
        console.send("W")
        console.wait_event(nonzero, start)
        console.inject("LOST")
        lost_index, _ = console.wait_event(lambda e: e["event"] == "ControlLost")
        console.wait_text("当前未持有控制权")
        console.wait_text(MAIN_PROMPT)
        console.inject("STATE 1 5 2")
        console.send("V")
        console.wait_text("当前未持有控制权")
        console.wait_text(MAIN_PROMPT)
        console.send("T")
        console.wait_text(MAIN_PROMPT)
        console.enter_move()
        console.pump(.4)
        self.assertFalse(any(nonzero(e) for e in console.events()[lost_index + 1:]))
        start = len(console.events())
        console.send("S")
        _, fresh = console.wait_event(nonzero, start)
        self.assertAlmostEqual(fresh["forward"], -.1, places=6)
        console.exit()
        self.assertEqual(sum(e["event"] == "TakeControl" for e in console.events()), 2)

    def test_delayed_old_write_error_does_not_fail_next_posture(self):
        console = self.session(FINISH_MS=-1, DEFER_COMMAND="SetMode")
        console.wait_text(MODE_PROMPT)
        console.send("3")
        console.wait_text(POSTURE_PROMPT)
        console.send("1")
        console.wait_text("等待机器人确认状态")
        console.inject("STATE 3 7 2")
        console.wait_text(MAIN_PROMPT)
        console.send("P")
        console.wait_text(POSTURE_PROMPT)
        console.send("2")
        console.wait_text(MAIN_PROMPT)
        console.send("P")
        console.wait_text(POSTURE_PROMPT)
        console.send("1")
        console.wait_text("等待机器人确认状态")
        start = len(console.events())
        console.inject("WRITE_ERROR SetMode")
        console.wait_event(lambda e: e["event"] == "WriteError", start)
        console.pump(.15)
        self.assertNotIn("写入失败".encode(), console.output[console.cursor:])
        self.assertNotIn(MAIN_PROMPT.encode(), console.output[console.cursor:])
        console.inject("STATE 3 7 2")
        console.wait_text("已上报目标状态")
        console.wait_text(MAIN_PROMPT)
        console.exit()

    def test_async_move_write_failure_stops_and_new_session_is_clean(self):
        console = self.session(DEFER_COMMAND="Move")
        console.choose()
        console.enter_move()
        start = len(console.events())
        console.send("W")
        console.wait_event(nonzero, start)
        console.inject("WRITE_ERROR Move")
        console.wait_text("Move 发送失败：Input/output error")
        console.wait_text(MAIN_PROMPT)
        moves = [e for e in console.events()[start:] if e["event"] == "Move"]
        self.assertEqual(sum(nonzero(e) for e in moves), 1)
        self.assertFalse(nonzero(moves[-1]))
        console.enter_move()
        console.pump(.1)
        start = len(console.events())
        console.send("S")
        _, move = console.wait_event(nonzero, start)
        self.assertAlmostEqual(move["forward"], -.1, places=6)
        console.inject("WRITE_OK Move")
        console.send("Q")
        console.wait_text(MAIN_PROMPT)
        console.exit()

    def test_reported_heading_mode_and_speed_are_not_command_values(self):
        console = self.session(HEAD_DIRECTION=2, ROBOT_MODE=1,
                               ACTUAL_FORWARD=-.23, ACTUAL_LATERAL=.125, ACTUAL_YAW=.75)
        console.choose()
        self.assertIn("头尾 尾为前 | 高级模式 NAV".encode(), console.output)
        console.enter_move()
        start = len(console.events())
        console.send("W")
        _, move = console.wait_event(nonzero, start)
        self.assertAlmostEqual(move["forward"], .1, places=6)
        console.send("I")
        console.wait_text("实际速度上报：前后=-0.230 m/s，横移=0.125 m/s，转向=0.750 rad/s")
        start = len(console.events())
        console.inject("TELEMETRY 1 2 0.25 -0.5 -0.75")
        console.wait_event(lambda e: e["event"] == "State" and e["head_direction"] == 1, start)
        console.send("I")
        console.wait_text("头尾 头为前 | 高级模式 SPORT")
        console.wait_text("实际速度上报：前后=0.250 m/s，横移=-0.500 m/s，转向=-0.750 rad/s")
        console.exit()

    def test_nonfinite_reported_speed_is_unavailable_not_zero(self):
        console = self.session(ACTUAL_FORWARD="nan")
        console.choose()
        self.assertIn("实际速度上报：未收到有效数据".encode(), console.output)
        self.assertNotIn("实际速度上报：前后=".encode(), console.output)
        console.exit()

    def test_move_and_zero_write_logs_are_bounded_and_not_physical_confirmation(self):
        console = self.session()
        console.choose()
        console.enter_move()
        output_start = len(console.output)
        event_start = len(console.events())
        console.send("W")
        console.wait_event(nonzero, event_start)
        console.wait_text("Move 发送完成（仅写入，不代表实际运动）")
        for _ in range(5):
            console.send("W")
            console.pump(.07)
        console.send(" ")
        console.wait_text("零速指令发送完成（仅写入，不代表实机已停稳）")
        output = console.output[output_start:].decode()
        self.assertEqual(output.count("Move 指令（比例）"), 1)
        self.assertEqual(output.count("Move 发送完成（仅写入，不代表实际运动）"), 1)
        self.assertEqual(output.count("零速指令发送完成"), 1)
        self.assertIn("left_right=0, forward_back=0.100000001, yaw=0", output)
        self.assertGreater(sum(nonzero(e) for e in console.events()[event_start:]), 3)
        console.exit()

    def test_release_ack_label_does_not_claim_a_new_reported_state(self):
        console = self.session(RELEASE_KEEP_SOURCE=1)
        console.choose()
        output_start = len(console.output)
        console.send("O")
        console.wait_text("控制权释放回执已确认")
        console.wait_text(MAIN_PROMPT)
        output = console.output[output_start:]
        self.assertNotIn("已上报目标状态".encode(), output)
        self.assertIn("控制权 未持有".encode(), output)
        console.exit()

    def test_stop_retirement_reports_old_move_failure_without_inventing_success(self):
        console = self.session(DEFER_COMMAND="Move")
        console.choose()
        console.enter_move()
        output_start = len(console.output)
        event_start = len(console.events())
        console.send("W")
        console.wait_event(nonzero, event_start)
        console.send(" ")
        console.wait_event(lambda e: e["event"] == "StopOK", event_start)
        console.inject("WRITE_ERROR Move")
        console.wait_text("Move 发送失败：Input/output error")
        console.wait_text("零速指令发送完成（仅写入，不代表实机已停稳）")
        self.assertNotIn("Move 发送完成".encode(), console.output[output_start:])
        console.send("Q")
        console.wait_text(MAIN_PROMPT)
        console.exit()

    def test_uncompleted_move_write_is_bounded_and_does_not_queue_repeats(self):
        console = self.session(DEFER_COMMAND="Move")
        console.choose()
        console.enter_move()
        start = len(console.events())
        console.send("W")
        _, first = console.wait_event(nonzero, start)
        for _ in range(4):
            console.pump(.1)
            console.send("W")
        console.wait_text("Move 写入超时")
        console.wait_text(MAIN_PROMPT)
        events = console.events()[start:]
        self.assertEqual(sum(nonzero(e) for e in events), 1)
        zero = next(e for e in events if e["event"] == "Move" and not nonzero(e))
        self.assertLess(zero["time"] - first["time"], .65)
        console.exit()

    def test_state_refresh_during_read_does_not_look_like_future_telemetry(self):
        console = self.session(PUBLISH_ON_STATE_READ=1)
        console.choose()
        console.enter_move()
        start = len(console.events())
        console.send("W")
        _, first = console.wait_event(nonzero, start)
        # Both move admission and every movement loop receive new, healthy
        # telemetry from IsConnected before the Console copies its cache.
        for _ in range(3):
            console.pump(.075)
            console.send("W")
        console.pump(.075)
        events = console.events()[start:]
        writes = [e for e in events if nonzero(e)]
        self.assertGreaterEqual(len(writes), 3)
        self.assertGreater(writes[-1]["time"] - first["time"], .1)
        self.assertGreater(sum(e["event"] == "PublishOnStateRead" for e in events), len(writes))
        self.assertNotIn("等待机器人状态".encode(), console.output)
        console.send("Q")
        console.wait_text(MAIN_PROMPT)
        console.exit()

    def test_failed_zero_blocks_nonzero_until_explicit_successful_retry(self):
        console = self.session(STOP_ERROR_COUNT=1)
        console.choose()
        console.enter_move()
        start = len(console.events())
        console.send("W")
        console.wait_event(nonzero, start)
        console.send(" ")
        failed, _ = console.wait_event(lambda e: e["event"] == "StopError", start)
        # A new direction arriving immediately after a failed stop cannot
        # restart the old movement session or bypass the unconfirmed zero.
        console.send("S")
        console.pump(.15)
        self.assertFalse(any(nonzero(e) for e in console.events()[failed + 1:]))
        console.wait_text(MAIN_PROMPT, timeout=.5)
        start = len(console.events())
        console.send("V")
        console.wait_text(MAIN_PROMPT, timeout=.5)
        self.assertFalse(any(e["event"] == "Move" for e in console.events()[start:]))
        console.send(" ")
        zero, _ = console.wait_event(lambda e: e["event"] == "StopOK", start)
        console.enter_move()
        start = len(console.events())
        console.send("S")
        fresh, movement = console.wait_event(nonzero, start)
        self.assertGreater(fresh, zero)
        self.assertAlmostEqual(movement["forward"], -.1, places=6)
        console.exit()

    def test_release_ack_revokes_local_ownership_with_lagging_source(self):
        console = self.session(RELEASE_KEEP_SOURCE=1)
        console.choose()
        start = len(console.events())
        console.send("O")
        _, ack = console.wait_event(lambda e: e["event"] == "Ack" and e["command"] == "ReleaseControl", start)
        console.wait_text(MAIN_PROMPT, timeout=.5)
        self.assertLess(time.monotonic() - ack["time"], .6)
        self.assertTrue(any(e["event"] == "State" and e["source"] == 2 for e in console.events()[start:]))
        console.send("V")
        console.wait_text(MAIN_PROMPT, timeout=.5)
        console.send("WSADJL")
        console.pump(.15)
        self.assertFalse(any(e["event"] == "Move" for e in console.events()[start:]))
        console.exit()
        self.assertEqual(sum(e["event"] == "ReleaseControl" for e in console.events()), 1)

    def test_release_request_revokes_local_ownership_before_delayed_ack(self):
        console = self.session(RELEASE_KEEP_SOURCE=1, DEFER_ACK_COMMAND="ReleaseControl")
        console.choose()
        start = len(console.events())
        console.send("O")
        console.wait_event(lambda e: e["event"] == "AckDeferred" and e["command"] == "ReleaseControl", start)
        console.send("E")
        console.wait_text(MAIN_PROMPT)
        # Model emergency recovery reported by another controller while the
        # Release receipt is still pending and source telemetry remains SDK.
        start = len(console.events())
        console.inject("SOFT 1")
        console.wait_event(lambda e: e["event"] == "State", start)
        console.send("V")
        console.wait_text(MAIN_PROMPT, timeout=.5)
        self.assertFalse(any(e["event"] == "Move" for e in console.events()[start:]))
        console.inject("ACK ReleaseControl")
        console.wait_event(lambda e: e["event"] == "Ack" and e["command"] == "ReleaseControl", start)
        console.exit()
        self.assertEqual(sum(e["event"] == "ReleaseControl" for e in console.events()), 1)

    def test_bracketed_paste_is_ignored_at_mode_and_posture_prompts(self):
        console = self.session()
        console.wait_text(MODE_PROMPT)
        start = len(console.events())
        console.paste("31X W/as/d/J/L 1234")
        console.pump(.25)
        self.assertIsNone(console.process.poll(), "a pasted X must not exit the program")
        self.assertFalse(any(e["event"] in {"SetMode", "StandUp", "LieDown", "Crawl", "Locked", "Move"}
                             for e in console.events()[start:]))
        self.assertNotIn(POSTURE_PROMPT.encode(), console.output[console.cursor:])
        console.send("1")
        console.wait_text(POSTURE_PROMPT)
        console.paste("4X 321E W/as/d/J/L")
        console.pump(.25)
        self.assertIsNone(console.process.poll())
        self.assertFalse(any(e["event"] in {"SetMode", "StandUp", "LieDown", "Crawl", "Locked", "Move", "SoftEmergencyStop"}
                             for e in console.events()[start:]))
        console.send("1")
        console.wait_text(MAIN_PROMPT)
        self.assertTrue(any(e["event"] == "StandUp" for e in console.events()[start:]))
        console.exit()

    def test_bracketed_paste_is_ignored_in_main_menu_and_movement(self):
        console = self.session()
        console.choose()
        start = len(console.events())
        console.paste("V W/as/d/J/L/X M 321 P 4 T O E R")
        console.pump(.25)
        self.assertIsNone(console.process.poll())
        action_names = {"SetMode", "StandUp", "LieDown", "Crawl", "Locked", "Move",
                        "TakeControl", "ReleaseControl", "SoftEmergencyStop"}
        self.assertFalse(any(e["event"] in action_names for e in console.events()[start:]))
        self.assertNotIn(MOVE_PROMPT.encode(), console.output[console.cursor:])
        console.enter_move()
        console.paste("w/as/d/J/L/X M321 P4 E R T O")
        console.pump(.3)
        self.assertIsNone(console.process.poll())
        self.assertFalse(any(e["event"] in action_names for e in console.events()[start:]))
        start = len(console.events())
        console.send("W")
        console.wait_event(nonzero, start)
        console.send("Q")
        console.wait_text(MAIN_PROMPT)
        console.exit()

    def test_one_hz_state_and_ack_in_either_order_remain_usable(self):
        for ack_delay in (10, 1400):
            with self.subTest(ack_delay=ack_delay):
                console = self.session(HEARTBEAT_MS=1000, STATE_ON_COMMAND=0, ACK_DELAY_MS=ack_delay)
                console.wait_text(MODE_PROMPT, timeout=4)
                console.wait_event(lambda e: e["event"] == "State" and e["source"] == 2)
                console.send("1")
                console.wait_text(POSTURE_PROMPT)
                start = len(console.events())
                console.send("1")
                console.wait_text(MAIN_PROMPT)
                events = console.events()
                final = next(e for e in events[start:] if e["event"] == "State" and e["motion"] == 5)
                ack = next(e for e in events[start:] if e["event"] == "Ack" and e["command"] == "StandUp")
                self.assertEqual(ack["time"] < final["time"], ack_delay == 10)
                console.enter_move()
                start = len(console.events())
                for _ in range(8):
                    console.send("W")
                    console.pump(.15)
                writes = [e for e in console.events()[start:] if nonzero(e)]
                self.assertGreaterEqual(len(writes), 3)
                self.assertGreater(writes[-1]["time"] - writes[0]["time"], 1.)
                self.assertNotIn("等待机器人状态".encode(), console.output)
                self.assertNotIn("状态转换未确认".encode(), console.output)
                console.send("Q")
                console.wait_text(MAIN_PROMPT)
                console.exit()

    def test_emergency_is_sent_before_blocking_zero_during_movement(self):
        console = self.session(STOP_DELAY_MS=500)
        console.choose()
        console.enter_move()
        start = len(console.events())
        console.send("W")
        console.wait_event(nonzero, start)
        start = len(console.events())
        sent = time.monotonic()
        console.send("E")
        emergency, event = console.wait_event(lambda e: e["event"] == "SoftEmergencyStop" and e["on"] == 1, start)
        self.assertLess(event["time"] - sent, .25)
        self.assertFalse(any(e["event"] == "Move" and not nonzero(e) and e["timeout"] == 500
                             for e in console.events()[start:emergency]))
        console.wait_text(MAIN_PROMPT, timeout=1.2)
        console.exit()

    def test_emergency_can_interrupt_posture_state_wait(self):
        console = self.session(FINISH_MS=-1, STOP_DELAY_MS=500)
        console.wait_text(MODE_PROMPT)
        console.send("1")
        console.wait_text(POSTURE_PROMPT)
        console.send("1")
        console.wait_text("等待机器人确认状态")
        start = len(console.events())
        sent = time.monotonic()
        console.send("E")
        _, event = console.wait_event(lambda e: e["event"] == "SoftEmergencyStop" and e["on"] == 1, start)
        self.assertLess(event["time"] - sent, .25)
        console.wait_text(MAIN_PROMPT, timeout=1.)
        console.exit()

    def test_take_ack_with_delayed_source_still_owes_release_on_exit(self):
        console = self.session(TAKE_SOURCE_DELAY_MS=2000)
        console.wait_event(lambda e: e["event"] == "Ack" and e["command"] == "TakeControl")
        console.exit()
        events = console.events()
        self.assertFalse(any(e["event"] == "State" and e["source"] == 2 for e in events))
        self.assertEqual(sum(e["event"] == "ReleaseControl" for e in events), 1)
        self.assertFalse(any(e["event"] == "Move" for e in events))

    def test_termination_signals_clean_up_motion_and_ownership(self):
        for termination in (signal.SIGTSTP, signal.SIGHUP, signal.SIGQUIT):
            with self.subTest(signal=termination.name):
                console = self.session()
                console.choose()
                console.enter_move()
                start = len(console.events())
                console.send("W")
                console.wait_event(nonzero, start)
                if termination == signal.SIGTSTP:
                    console.send(b"\x1a")  # Ctrl+Z, interpreted by the controlling PTY.
                else:
                    console.process.send_signal(termination)
                console.process.wait(timeout=1.5)
                self.assertEqual(console.process.returncode, 0)
                events = console.events()
                release = next(i for i, e in enumerate(events) if e["event"] == "ReleaseControl")
                moves = [e for e in events[:release] if e["event"] == "Move"]
                self.assertFalse(nonzero(moves[-1]))
                self.assertTrue(any(e["event"] == "Disconnect" for e in events[release + 1:]))

    def test_lone_escape_does_not_consume_a_later_emergency_key(self):
        console = self.session()
        console.choose()
        console.enter_move()
        start = len(console.events())
        console.send("W")
        console.wait_event(nonzero, start)
        console.send(b"\x1b")
        console.pump(.12)
        start = len(console.events())
        sent = time.monotonic()
        console.send("E")
        _, event = console.wait_event(lambda e: e["event"] == "SoftEmergencyStop" and e["on"] == 1, start, timeout=.6)
        self.assertLess(event["time"] - sent, .25)
        console.wait_text(MAIN_PROMPT, timeout=1.)
        console.exit()

    def test_unresolved_same_action_ack_cannot_confirm_a_new_request(self):
        console = self.session(FINISH_MS=-1, DEFER_ACK_COMMAND="StandUp")
        console.wait_text(MODE_PROMPT)
        console.send("1")
        console.wait_text(POSTURE_PROMPT)
        console.send("1")
        console.wait_text("等待机器人确认状态")
        console.wait_event(lambda e: e["event"] == "AckDeferred" and e["command"] == "StandUp")
        console.send("E")
        console.wait_text(MAIN_PROMPT)
        console.send("R")
        console.wait_text(MAIN_PROMPT)
        start = len(console.events())
        console.inject("STATE 1 2 2")
        console.wait_event(lambda e: e["event"] == "State" and e["motion"] == 2, start)
        console.send("P")
        console.wait_text(POSTURE_PROMPT)
        console.send("1")
        console.pump(.2)
        self.assertEqual(sum(e["event"] == "StandUp" for e in console.events()), 1)
        console.wait_text(MAIN_PROMPT, timeout=.5)
        start = len(console.events())
        console.inject("ACK StandUp")
        console.wait_event(lambda e: e["event"] == "Ack" and e["command"] == "StandUp", start)
        console.send("P")
        console.wait_text(POSTURE_PROMPT)
        console.send("1")
        console.wait_text("等待机器人确认状态")
        self.assertEqual(sum(e["event"] == "StandUp" for e in console.events()), 2)
        console.inject("STATE 1 5 2")
        console.pump(.2)
        self.assertNotIn(MAIN_PROMPT.encode(), console.output[console.cursor:])
        console.inject("ACK StandUp")
        console.wait_text(MAIN_PROMPT)
        console.exit()

    def test_pending_nonzero_requires_trailing_zero_after_write_retirement(self):
        console = self.session(DEFER_COMMAND="Move", STOP_DELAY_MS=100)
        console.choose()
        console.enter_move()
        start = len(console.events())
        console.send("W")
        console.wait_event(nonzero, start)
        console.send(" ")
        initial_zero, _ = console.wait_event(lambda e: e["event"] == "Move" and not nonzero(e), start)
        console.wait_event(lambda e: e["event"] == "StopOK", initial_zero + 1)
        console.send("S")
        console.pump(.05)
        self.assertEqual(sum(nonzero(e) for e in console.events()[start:]), 1)
        retire_start = len(console.events())
        console.inject("WRITE_OK Move")
        retired, _ = console.wait_event(lambda e: e["event"] == "WriteOK" and e["command"] == "Move", retire_start)
        trailing, _ = console.wait_event(lambda e: e["event"] == "Move" and not nonzero(e), retired + 1)
        self.assertGreater(trailing, initial_zero)
        console.send("S")
        console.pump(.04)
        self.assertEqual(sum(nonzero(e) for e in console.events()[start:]), 1)
        cleared, _ = console.wait_event(lambda e: e["event"] == "StopOK", trailing + 1)
        # The fixture callback precedes the application's polling of its write
        # result. Wait for the application boundary before sending fresh input;
        # keys arriving during stop retirement must remain discarded.
        console.wait_text("零速指令发送完成（仅写入，不代表实机已停稳）")
        fresh_start = len(console.events())
        console.send("S")
        fresh, movement = console.wait_event(nonzero, fresh_start)
        self.assertGreater(fresh, cleared)
        self.assertAlmostEqual(movement["forward"], -.1, places=6)
        console.inject("WRITE_OK Move")
        console.send("Q")
        console.wait_text(MAIN_PROMPT)
        console.exit()

    def test_emergency_interrupts_pending_async_zero_without_waiting_receipt(self):
        console = self.session(STOP_DELAY_MS=500)
        console.choose()
        console.enter_move()
        start = len(console.events())
        console.send("W")
        console.wait_event(nonzero, start)
        console.send(" ")
        zero, _ = console.wait_event(lambda e: e["event"] == "Move" and not nonzero(e) and e["timeout"] == 0, start)
        sent = time.monotonic()
        console.send("E")
        emergency, event = console.wait_event(lambda e: e["event"] == "SoftEmergencyStop" and e["on"] == 1, zero + 1)
        self.assertLess(event["time"] - sent, .25)
        self.assertFalse(any(e["event"] == "StopOK" for e in console.events()[zero + 1:emergency]))
        console.wait_text(MAIN_PROMPT, timeout=1.)
        console.exit()

    def test_immediate_nonzero_api_error_without_callback_can_retire_and_retry(self):
        console = self.session(IMMEDIATE_MOVE_ERROR_COUNT=1)
        console.choose()
        console.enter_move()
        start = len(console.events())
        console.send("W")
        rejected, _ = console.wait_event(lambda e: e["event"] == "ImmediateMoveError", start)
        zero, _ = console.wait_event(lambda e: e["event"] == "StopOK", rejected + 1)
        console.wait_text(MAIN_PROMPT, timeout=1.)
        self.assertNotIn("超时".encode(), console.output)
        console.enter_move()
        start = len(console.events())
        console.send("S")
        fresh, movement = console.wait_event(nonzero, start)
        self.assertGreater(fresh, zero)
        self.assertAlmostEqual(movement["forward"], -.1, places=6)
        console.exit()

    def test_repeated_space_does_not_queue_zeros_behind_unresolved_zero(self):
        console = self.session(ZERO_DEFER_CMD=1)
        console.choose()
        console.enter_move()
        start = len(console.events())
        console.send("W")
        console.wait_event(nonzero, start)
        console.send(" ")
        console.wait_event(lambda e: e["event"] == "WriteDeferred" and e["command"] == "Zero", start)
        console.wait_text(MAIN_PROMPT, timeout=1.)
        for _ in range(2):
            console.send(" ")
            console.pump(.6)
        zero_count = sum(e["event"] == "Move" and not nonzero(e) for e in console.events()[start:])
        self.assertEqual(zero_count, 1)
        retire_start = len(console.events())
        console.inject("WRITE_OK Zero")
        console.wait_event(lambda e: e["event"] == "StopOK", retire_start)
        retry_start = len(console.events())
        console.send(" ")
        recovered, _ = console.wait_event(lambda e: e["event"] == "StopOK", retry_start)
        console.enter_move()
        fresh_start = len(console.events())
        console.send("S")
        fresh, movement = console.wait_event(nonzero, fresh_start)
        self.assertGreater(fresh, recovered)
        self.assertAlmostEqual(movement["forward"], -.1, places=6)
        console.exit()

    def test_app_takeover_after_take_ack_fences_old_grant_and_requires_new_ack(self):
        for retry in (False, True):
            with self.subTest(retry=retry):
                console = self.session(TAKE_SOURCE_DELAY_MS=2000, DEFER_ACK_COMMAND="TakeControl")
                console.wait_event(lambda e: e["event"] == "AckDeferred" and e["command"] == "TakeControl")
                start = len(console.events())
                console.inject("ACK TakeControl")
                console.wait_event(lambda e: e["event"] == "Ack" and e["command"] == "TakeControl", start)
                console.inject("STATE 1 2 1")
                console.wait_event(lambda e: e["event"] == "State" and e["source"] == 1, start)
                console.inject("STATE 1 2 2")
                console.wait_event(lambda e: e["event"] == "State" and e["source"] == 2, start)
                console.wait_text(MODE_PROMPT, timeout=4)
                console.send("1")
                console.wait_text(POSTURE_PROMPT)
                console.send("1")
                console.wait_text(MAIN_PROMPT)
                self.assertFalse(any(e["event"] in {"StandUp", "SetMode", "Move"} for e in console.events()))
                console.send("V")
                console.wait_text(MAIN_PROMPT, timeout=.5)
                if not retry:
                    app_start = len(console.events())
                    console.inject("STATE 1 2 1")
                    console.wait_event(lambda e: e["event"] == "State" and e["source"] == 1, app_start)
                    console.exit()
                    self.assertFalse(any(e["event"] == "ReleaseControl" for e in console.events()))
                    continue
                fresh_start = len(console.events())
                console.send("T")
                console.wait_event(lambda e: e["event"] == "AckDeferred" and e["command"] == "TakeControl", fresh_start)
                self.assertEqual(sum(e["event"] == "TakeControl" for e in console.events()), 2)
                console.pump(.15)
                self.assertNotIn(MAIN_PROMPT.encode(), console.output[console.cursor:])
                self.assertFalse(any(e["event"] in {"StandUp", "SetMode", "Move"} for e in console.events()))
                console.inject("ACK TakeControl")
                console.wait_text(MAIN_PROMPT)
                console.send("P")
                console.wait_text(POSTURE_PROMPT)
                console.send("1")
                console.wait_text(MAIN_PROMPT)
                console.enter_move()
                fresh_start = len(console.events())
                console.send("S")
                _, movement = console.wait_event(nonzero, fresh_start)
                self.assertAlmostEqual(movement["forward"], -.1, places=6)
                console.exit()
                self.assertEqual(sum(e["event"] == "ReleaseControl" for e in console.events()), 1)


if __name__ == "__main__":
    unittest.main(verbosity=2)
