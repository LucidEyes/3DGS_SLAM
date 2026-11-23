"""Wait for one idle Blackwell GPU, then run the SLAM benchmark exactly once.

Standard library only. This process does not create a CUDA context. A sampled
utilization below 5% AND used memory below 1,000,000,000 bytes on the SAME GPU
must persist for at least 300 seconds. Poll errors, missing GPUs, or sampling
gaps longer than 30 seconds reset the timer. No GPU reservation is implied.
"""

import argparse
import fcntl
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import traceback
from uuid import uuid4

from gpu_metrics import atomic_json, query_gpus, timestamp


ROOT = Path(__file__).resolve().parents[1]
WORK = ROOT / ".deployment/gpu-watch"
INTERVAL = 10.0
HOLD_SECONDS = 300.0
MEMORY_LIMIT_BYTES = 1_000_000_000
UTILIZATION_LIMIT = 5.0


class IdleTracker:
    def __init__(self):
        self.since = {}
        self.previous = None

    def reset(self):
        self.since.clear()
        self.previous = None

    def update(self, gpus, now):
        if self.previous is not None and (now - self.previous > 3 * INTERVAL or now < self.previous):
            self.since.clear()
        self.previous = now
        seen, candidates = set(), []
        for gpu in gpus:
            if "blackwell" not in gpu["name"].lower():
                continue
            uuid = gpu["uuid"]
            seen.add(uuid)
            memory, util = gpu["memory_used_mib"], gpu["utilization_percent"]
            eligible = (math.isfinite(memory) and math.isfinite(util)
                        and 0 <= memory * 2**20 < MEMORY_LIMIT_BYTES
                        and 0 <= util < UTILIZATION_LIMIT)
            if eligible:
                self.since.setdefault(uuid, now)
            else:
                self.since.pop(uuid, None)
            duration = now - self.since[uuid] if uuid in self.since else 0.0
            candidates.append(dict(gpu, eligible=eligible, idle_seconds=duration,
                                   remaining_seconds=max(0., HOLD_SECONDS - duration)))
        for uuid in set(self.since) - seen:
            self.since.pop(uuid)
        return candidates


def log(message):
    line = f"[{timestamp()}] {message}"
    print(line, flush=True)
    with (WORK / "monitor.log").open("a") as output:
        output.write(line + "\n")


def save_state(document, **updates):
    document.update(updated_at=timestamp(), **updates)
    atomic_json(WORK / "status.json", document)


def monitor():
    WORK.mkdir(parents=True, exist_ok=True)
    with (WORK / "monitor.lock").open("a") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            print("A GPU monitor is already running; see .deployment/gpu-watch/status.json", flush=True)
            return 2
        (WORK / "monitor.pid").write_text(str(os.getpid()) + "\n")
        state = dict(pid=os.getpid(), started_at=timestamp(), state="waiting", candidates=[],
                     thresholds=dict(utilization_below_percent=UTILIZATION_LIMIT,
                                     memory_used_below_bytes=MEMORY_LIMIT_BYTES,
                                     continuous_seconds=HOLD_SECONDS, interval_seconds=INTERVAL,
                                     reset_gap_seconds=INTERVAL * 3))
        save_state(state)
        tracker = IdleTracker()
        benchmark = None
        def interrupted(signum, frame):
            raise KeyboardInterrupt(f"Received signal {signum}")
        signal.signal(signal.SIGTERM, interrupted)
        signal.signal(signal.SIGINT, interrupted)
        try:
            log(f"Monitor started, PID={os.getpid()}; waiting for one Blackwell GPU below 5% and 1 GB for 300 seconds")
            last_notice, previous_eligibility = 0., None
            with (WORK / "samples.jsonl").open("a", buffering=1) as samples:
                while True:
                    try:
                        candidates = tracker.update(query_gpus(), time.monotonic())
                        qualified = [gpu for gpu in candidates if gpu["idle_seconds"] >= HOLD_SECONDS and gpu["eligible"]]
                        if qualified:
                            # Validate again immediately before selecting the GPU.
                            candidates = tracker.update(query_gpus(), time.monotonic())
                            qualified = [gpu for gpu in candidates if gpu["idle_seconds"] >= HOLD_SECONDS and gpu["eligible"]]
                        samples.write(json.dumps(dict(time=timestamp(), candidates=candidates), ensure_ascii=False) + "\n")
                        save_state(state, candidates=candidates, last_error=None)
                        eligibility = [(gpu["uuid"], gpu["eligible"]) for gpu in candidates]
                        if eligibility != previous_eligibility or time.monotonic() - last_notice >= 60:
                            details = "; ".join(f"GPU {g['index']}: util={g['utilization_percent']:.0f}%, used={g['memory_used_mib']:.0f} MiB, idle={g['idle_seconds']:.0f}/300s" for g in candidates)
                            log(details or "No Blackwell GPUs found; waiting")
                            previous_eligibility, last_notice = eligibility, time.monotonic()
                        if qualified:
                            selected = sorted(qualified, key=lambda gpu: (-gpu["idle_seconds"], gpu["index"]))[0]
                            break
                    except Exception as exc:
                        tracker.reset()
                        samples.write(json.dumps(dict(time=timestamp(), error=str(exc))) + "\n")
                        save_state(state, candidates=[], last_error=str(exc))
                        log(f"GPU query failed; all idle timers reset: {exc}")
                    time.sleep(INTERVAL)

            output = ROOT / ".deployment/benchmarks" / (time.strftime("%Y%m%d-%H%M%S") + "-" + uuid4().hex[:8])
            command = ["bash", str(ROOT / "deployment/run_benchmark.sh"), "--gpu-uuid", selected["uuid"], "--output-dir", str(output)]
            # Keep suite stdout outside its output directory: the suite creates
            # that directory exclusively to prevent overwriting older results.
            console = output.with_suffix(".console.log")
            console.parent.mkdir(parents=True, exist_ok=True)
            save_state(state, state="starting_benchmark", selected_gpu=selected, output_directory=str(output),
                       console_log=str(console), command=command)
            log(f"Idle condition satisfied on GPU {selected['index']} ({selected['uuid']}); running one benchmark: {output}")
            with console.open("w") as handle:
                benchmark = subprocess.Popen(command, cwd=ROOT, stdin=subprocess.DEVNULL, stdout=handle,
                                             stderr=subprocess.STDOUT, start_new_session=True)
                save_state(state, state="benchmark_running", benchmark_pid=benchmark.pid)
                code = benchmark.wait()
            save_state(state, state="completed" if code == 0 else "failed", returncode=code, finished_at=timestamp())
            log(f"Benchmark exited {code}; monitor exiting. Report: {output / 'report.md'}; console: {console}")
            return 0 if code == 0 else 1
        except KeyboardInterrupt:
            if benchmark is not None and benchmark.poll() is None:
                log("Stopping benchmark and allowing it to save results and clean up its children")
                benchmark.send_signal(signal.SIGTERM)
                try:
                    benchmark.wait(timeout=180)
                except subprocess.TimeoutExpired:
                    log("Benchmark did not stop within 180s; terminating its process group")
                    os.killpg(benchmark.pid, signal.SIGKILL)
                    benchmark.wait()
            save_state(state, state="stopped", finished_at=timestamp())
            log("Monitor stopped")
            return 130
        except Exception as exc:
            save_state(state, state="failed", last_error=str(exc), finished_at=timestamp())
            log(traceback.format_exc())
            return 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--detach", action="store_true", help="Start in the background; wait for startup confirmation")
    group.add_argument("--status", action="store_true", help="Show the most recent status file")
    group.add_argument("--stop", action="store_true", help="Stop the process owning the monitor lock")
    args = parser.parse_args()
    if args.status:
        print((WORK / "status.json").read_text() if (WORK / "status.json").exists() else "Monitor has not been started")
        return 0
    if args.stop:
        # Hold no lock here: the running monitor owns it until after cleanup.
        state = json.loads((WORK / "status.json").read_text())
        pid = state["pid"]
        try:
            commandline = (Path("/proc") / str(pid) / "cmdline").read_bytes().split(b"\0")
        except FileNotFoundError:
            print("Monitor already exited")
            return 0
        if str(Path(__file__).resolve()).encode() not in commandline:
            raise SystemExit("PID no longer belongs to this monitor; refusing to signal it")
        os.kill(pid, signal.SIGTERM)
        print(f"Stop requested for monitor PID={pid}; see status.json for completion")
        return 0
    if args.detach:
        WORK.mkdir(parents=True, exist_ok=True)
        with (WORK / "console.log").open("a") as console:
            process = subprocess.Popen([sys.executable, "-u", str(Path(__file__).resolve())], cwd=ROOT,
                                       stdin=subprocess.DEVNULL, stdout=console, stderr=subprocess.STDOUT,
                                       start_new_session=True)
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            if process.poll() is not None:
                if process.returncode == 2:
                    print("Monitor already running; see .deployment/gpu-watch/status.json")
                    return 0
                raise SystemExit(f"Monitor startup failed ({process.returncode}); see {WORK / 'console.log'}")
            try:
                state = json.loads((WORK / "status.json").read_text())
                if state["pid"] == process.pid:
                    print(f"Background monitor started: PID={process.pid}; status={WORK / 'status.json'}")
                    return 0
            except (FileNotFoundError, json.JSONDecodeError):
                pass
            time.sleep(.1)
        raise SystemExit(f"Monitor startup timed out; inspect PID={process.pid} and {WORK / 'console.log'}")
    return monitor()


if __name__ == "__main__":
    raise SystemExit(main())
