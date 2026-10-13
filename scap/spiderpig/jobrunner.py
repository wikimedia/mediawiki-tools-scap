from contextlib import contextmanager
from dataclasses import dataclass, field
import datetime
import json
import logging
import os
import queue
import signal
import stat
import subprocess
import threading
import time
from typing import List, Optional, Tuple

import scap.cli as cli
from scap.metrics import Metrics
from scap.interaction import TerminalIO
import scap.logstash_poller as logstash_poller
import scap.spiderpig.reminder as reminder

import scap.spiderpig
from scap.spiderpig.model import (
    JobrunnerStatus,
    Job,
    Interaction,
    Interruption,
    setup_db,
)

from sqlalchemy import Engine, null
from sqlalchemy.orm import Session


@cli.command(
    "spiderpig-jobrunner",
    help="Run the SpiderPig Job Runner",
    primary_deploy_server_only=True,
)
class JobRunner(cli.Application):
    @cli.argument(
        "--polling-interval",
        default=2.0,
        type=float,
        help="How often to check for new jobs (in seconds). Default is 2.",
    )
    def main(self, *extra_args):
        # Ensure that SIGINT is not being ignored so that the jobrunner and its
        # subprocesses can be interrupted, even if the jobrunner is started like
        # `scap spiderpig-jobrunner &`
        signal.signal(signal.SIGINT, signal.SIG_DFL)

        with self.lock(
            self.spiderpig_jobrunner_lockfile(),
            kind="spiderpig-jobrunner",
            reason="Spiderpig jobrunner running",
            timeout=0,
            do_global_lock=False,
        ):
            logger = self.get_logger()
            logger.info(
                "SpiderPig Job Runner started.  Checking for new jobs every %s seconds",
                self.arguments.polling_interval,
            )

            self.started_at = time.time()

            spiderpig_dir = self.spiderpig_dir()
            os.makedirs(spiderpig_dir, exist_ok=True)
            os.chmod(spiderpig_dir, 0o770 | stat.S_ISGID)

            logdir = self.spiderpig_joblogdir()
            os.makedirs(logdir, exist_ok=True)
            os.chmod(logdir, 0o770 | stat.S_ISGID)

            if self.config["logstash_url"]:
                threading.Thread(
                    target=logstash_poller.main,
                    daemon=True,
                    args=(
                        self.config,
                        logger,
                        spiderpig_dir,
                    ),
                ).start()

            db_filename = self.spiderpig_dbfile()
            engine = scap.spiderpig.engine(db_filename)
            setup_db(engine, db_filename)

            if not self.config["spiderpig_url"]:
                raise SystemExit("'spiderpig_url' is not set in scap configuration")

            threading.Thread(
                target=reminder.mainloop,
                daemon=True,
                args=(
                    self.config,
                    logger,
                    db_filename,
                ),
            ).start()

            with Session(engine) as session:
                self._clear_orphaned_jobs(session)
                JobrunnerStatus.set_pid(session, os.getpid())

                # The queue of each job that a worker is running.
                workers = {}

                try:
                    while True:
                        reap_workers(workers)

                        job = Job.pop(session, set(workers))
                        if job is None:
                            time.sleep(self.arguments.polling_interval)
                            continue

                        workers[job.queue] = start_worker(
                            job, engine, logger, logdir, self.metrics
                        )
                finally:
                    JobrunnerStatus.set_pid(session, None)

    def _clear_orphaned_jobs(self, session: Session):
        orphaned_jobs = (
            session.query(Job)
            .filter(
                Job.started_at != null(),
                Job.finished_at == null(),
            )
            .all()
        )
        for job in orphaned_jobs:
            job.set_status(session, "orphaned")
            job.finish(session, None)


def start_worker(
    job: Job, engine: Engine, logger: logging.Logger, logdir: str, metrics: Metrics
) -> threading.Thread:
    """Starts a thread that runs one job."""
    metrics.spiderpig_job_queue_wait_duration.observe(
        job.started_at - job.queued_at, type=job.type.value
    )
    thread = threading.Thread(
        target=_run_job_in_thread,
        name=f"job-{job.id}",
        daemon=True,
        args=(job.id, engine, logger, logdir, metrics),
    )
    thread.start()
    return thread


def _run_job_in_thread(
    job_id: int, engine: Engine, logger: logging.Logger, logdir: str, metrics: Metrics
):
    """Runs one job to its end.

    The session belongs to this thread.  A Session and the transactions that it
    starts are for one thread only.
    """
    with Session(engine) as session:
        job = Job.get(session, job_id)
        exit_status = None
        try:
            exit_status = run_job(job, engine, session, logger, logdir)
        except Exception:
            logger.exception("Job %d ended with an unhandled error", job_id)
        finally:
            job.finish(session, exit_status)
            metrics.spiderpig_job_duration.observe(
                job.finished_at - job.started_at,
                type=job.type.value,
                exit_status="none" if exit_status is None else exit_status,
            )


def reap_workers(workers: dict):
    done = [name for name, thread in workers.items() if not thread.is_alive()]
    for name in done:
        workers.pop(name).join()


class EndOfStdout:
    pass


@dataclass
class RunningJob:
    engine: Engine
    job_id: int
    proc: subprocess.Popen
    iokey: str
    job_queue: queue.Queue = field(default_factory=queue.Queue)
    stop: threading.Event = field(default_factory=threading.Event)
    db_monitors: List[threading.Thread] = field(default_factory=list)

    def monitor_output(self):
        while not self.stop.is_set():
            line = self.proc.stdout.readline()
            if not line:
                self.job_queue.put(EndOfStdout())
                break
            output, msg = self.decode_message(line)
            # A string is a line of output.  A dictionary is a message.
            if output:
                self.job_queue.put(output)
            if msg:
                self.job_queue.put(msg)

    def decode_message(self, line) -> Tuple[str, Optional[dict]]:
        """
        Returns the output on `line` before the message, and the message.
        Returns `line` and None if `line` has no message.
        """
        if self.iokey not in line:
            return line, None

        # Output with no newline can come before the message.  For example,
        # a scap subcommand writes "\x1b[0m" when it exits.
        for start in [i for i, char in enumerate(line) if char == "{"]:
            try:
                msg = json.loads(line[start:])
            except ValueError:
                continue
            if msg.get("iokey") != self.iokey:
                break
            # Discard the iokey before returning the message
            del msg["iokey"]
            return line[:start], msg

        return line, None

    def monitor_interruptions(self):
        POLLING_INTERVAL = 1.0

        with Session(self.engine) as session:
            while not self.stop.is_set():
                i = Interruption.pop(session, self.job_id)
                if i is None:
                    session.rollback()
                    self.stop.wait(POLLING_INTERVAL)
                    continue
                # Found an interruption
                self.job_queue.put(i)

    def monitor_interaction_responses(self):
        POLLING_INTERVAL = 1.0

        with Session(self.engine) as session:
            while not self.stop.is_set():
                resp = Interaction.pop_responded(session, self.job_id)
                if resp:
                    self.job_queue.put(resp)
                else:
                    self.stop.wait(POLLING_INTERVAL)
                    continue

    def start_monitors(self):
        threading.Thread(target=self.monitor_output, daemon=True).start()
        for monitor in [self.monitor_interruptions, self.monitor_interaction_responses]:
            thread = threading.Thread(target=monitor, daemon=True)
            thread.start()
            self.db_monitors.append(thread)

    def stop_monitors(self):
        self.stop.set()
        # A monitor that outlives the job could open a connection after the
        # engine is disposed.
        for thread in self.db_monitors:
            thread.join()

    def get(self):
        return self.job_queue.get()


@contextmanager
def running_job(engine: Engine, job_id: int, proc: subprocess.Popen, iokey: str):
    rj = RunningJob(engine, job_id, proc, iokey)
    rj.start_monitors()
    try:
        yield rj
    finally:
        rj.stop_monitors()


def run_job(
    job: Job,
    engine: Engine,
    session: Session,
    logger: logging.Logger,
    logdir: str,
) -> Optional[int]:
    """
    Returns the exit status of the subprocess (if any)
    """
    logger.info(
        "Running job %d created by %s at %s",
        job.id,
        job.user,
        datetime.datetime.fromtimestamp(job.queued_at, datetime.timezone.utc).ctime(),
    )

    i = Interruption.peek(session, job.id)
    if i:
        logger.warning(
            "Job %d was interrupted by %s before it started.", job.id, i.user
        )
        return

    command = json.loads(job.command)
    logger.info("Command: %s", command)

    jsonlogfile = os.path.join(logdir, f"{job.id}.log.jsonl")
    jsonloglasttimestamp = time.time()

    iokey = hex(int.from_bytes(os.urandom(32), "big"))  # 256 random bits

    env = os.environ.copy()
    env["SPIDERPIG_REAL_USER"] = job.user
    env["SPIDERPIG_IO_KEY"] = iokey
    env["FORCE_COLOR"] = "1"

    with open(jsonlogfile, "w") as jsonlogstream:

        def jsonlog(payload: dict):
            nonlocal jsonloglasttimestamp

            now = time.time()
            gap = now - jsonloglasttimestamp
            jsonloglasttimestamp = now

            rec = {"timestamp": now, "payload": payload, "gap": gap}
            print(json.dumps(rec), file=jsonlogstream, flush=True)

        def log(line, level=logging.DEBUG, dojsonlog=True):
            """
            Add a line of subprocess output to the logfile.  'line' is usually
            terminated by a newline.
            """
            line_stripped = line.rstrip()

            logger.log(level, "[job %d] %s", job.id, line_stripped)
            if dojsonlog:
                jsonlog({"type": "line", "line": line_stripped})

        try:
            p = subprocess.Popen(
                command,
                text=True,
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                env=env,
                preexec_fn=os.setsid,
            )
        except Exception as e:
            msg = f"Failed to start {command}: {e}\n"
            log(msg, logging.ERROR)
            return

        # `with p` closes its pipes on every path out of this block.
        with p:
            with running_job(engine, job.id, p, iokey) as rj:
                job_status = None
                old_job_status = None

                while True:
                    got = rj.get()

                    if isinstance(got, EndOfStdout):
                        break

                    if isinstance(got, Interruption):
                        i = got
                        msg = f"[Jobrunner: {i.user} {i.type}ed]\n"
                        log(msg, logging.WARNING)
                        jsonlog(
                            {
                                "type": "signal",
                                "user": i.user,
                                "signal": i.type,
                            }
                        )
                        signo = (
                            signal.SIGINT if i.type == "interrupt" else signal.SIGKILL
                        )
                        os.killpg(os.getpgid(p.pid), signo)
                        continue

                    if isinstance(got, str):
                        log(got)
                        continue

                    if isinstance(got, dict):
                        msg = got
                        jsonlog(msg)

                        type = msg.get("type")

                        if type == "status":
                            job_status = msg.get("status")
                            job.set_status(session, job_status)
                            continue

                        if type == "line":
                            line = msg.get("line") + "\n"
                            sensitive = msg.get("sensitive")
                            if not sensitive:
                                log(line, dojsonlog=False)
                            continue

                        if type == "progress":
                            progress = msg["progress"]
                            job.set_progress(session, progress)
                            continue

                        if type != "interaction":
                            logger.warning(
                                "Unexpected message type '%s' received from subprocess.  Ignoring.",
                                type,
                            )
                            continue
                        # Set up an interaction
                        subtype = msg.get("subtype")
                        if subtype not in ["choices", "input_line"]:
                            logger.warning(
                                "Unexpected interaction type '%s' received from subprocess.  Ignoring.",
                                subtype,
                            )
                            continue
                        prompt = msg["prompt"]
                        choices = msg["choices"] if subtype == "choices" else None
                        default = msg.get("default")
                        details = msg.get("details")
                        details_title = msg.get("details_title")

                        if details:
                            jsonlog(
                                {"type": "line", "line": details, "sensitive": True}
                            )

                        # Show the terminal style prompt in the job log
                        if subtype == "input_line":
                            log(prompt)
                        else:
                            log(
                                TerminalIO.generate_prompt_text(
                                    prompt, choices, default
                                )
                            )

                        Interaction.register(
                            session,
                            job.id,
                            subtype,
                            prompt,
                            choices,
                            default,
                            details,
                            details_title,
                        )
                        old_job_status = job_status
                        job.set_status(session, "Awaiting user interaction")
                        logger.info("Waiting for an interaction")
                        continue

                    if isinstance(got, Interaction):
                        message = (
                            f"User '{got.responded_by}' responded with '{got.response}'"
                        )
                        logger.info(message)
                        jsonlog(
                            {
                                "type": "response",
                                "user": got.responded_by,
                                "response": got.response,
                            }
                        )
                        print(got.response, file=rj.proc.stdin, flush=True)
                        job.set_status(session, old_job_status)
                        continue

                    raise Exception(f"Unexpected item retrieved from job_queue: {got}")

            p.stdin.close()
            exit_status = p.wait()
            jsonlog({"type": "exit", "status": exit_status})
            if exit_status == 0:
                final_status = f"Job {job.id} finished normally"
            elif exit_status < 0:
                final_status = f"Job {job.id} terminated by signal {-exit_status}"
            else:
                final_status = f"Job {job.id} finished with status {exit_status}"
            logger.info(final_status)
            job.set_status(session, final_status)

            return exit_status
