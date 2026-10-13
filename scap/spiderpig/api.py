import asyncio
import base64
import uuid
import cas
from contextlib import asynccontextmanager
from datetime import datetime
import fcntl
import functools
import hashlib
import html
import json
import logging
import os
import pyotp
import qrcode
import re
import socket
import stat
import subprocess
import sys
import time
import urllib.parse

# Workaround for Debian Buster
try:
    import uvicorn
except ImportError:
    uvicorn = None

if sys.version_info < (3, 9):
    from typing_extensions import Annotated
else:
    from typing import Annotated

from typing import List, Optional

import prometheus_client
import prometheus_client.exposition
from prometheus_fastapi_instrumentator import Instrumentator
from pydantic import BaseModel

from fastapi import (
    Depends,
    FastAPI,
    HTTPException,
    Request,
    Query,
    Body,
    Response,
)
from fastapi.encoders import jsonable_encoder
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import (
    FileResponse,
    StreamingResponse,
    RedirectResponse,
    JSONResponse,
)
from fastapi.staticfiles import StaticFiles

from sqlalchemy import Engine, func, select
from sqlalchemy.orm import Session

from scap import cli, kubernetes, log, metrics, utils, gerrit, train, logstash_poller
from scap.deploy_service import (
    Catalog,
    InvalidDeployServiceConfig,
    load_catalog,
    load_primary_datacenter,
    plan,
    release_choices,
)

import scap.spiderpig
from scap.spiderpig.events import Broadcaster
from scap.spiderpig.model import (
    ErrorNote,
    ErrorNoteUpdate,
    JobrunnerStatus,
    Job,
    JobType,
    Interaction,
    Interruption,
    AlreadyResponded,
    ServiceDeployment,
    TrainPromotion,
    TrainStatus,
    UnknownQueue,
    User,
)
from scap.spiderpig.session import SessionCookie

# Must be 30 seconds to be compatible with apps such as Google Authenticator.
OTP_TIMEOUT = 30
MAX_2FA_FAILURES = 5
TWO_FA_FAILURE_WINDOW_SECONDS = 10 * 60
TWO_FA_LOCKOUT_SECONDS = 15 * 60


def get_or_init_dbuser(session: Session, username: str) -> User:
    user = User.get(session, username)
    if not user:
        user = User.add(session, username, pyotp.random_base32())
    return user


def get_pyotp(dbuser: User) -> pyotp.TOTP:
    return pyotp.TOTP(dbuser.otp_seed, interval=OTP_TIMEOUT)


def validate_otp(dbuser: User, supplied_otp: str) -> bool:
    if (
        supplied_otp == dbuser.last_2fa_code
        and time.time() < dbuser.last_2fa_time + OTP_TIMEOUT
    ):
        # Don't allow reuse of the last code if it is still within its validity window.
        return False

    return get_pyotp(dbuser).verify(supplied_otp, valid_window=1)


@cli.command(
    "spiderpig-otp",
    help="Generate a one-time password for logging into spiderpig",
    primary_deploy_server_only=True,
)
class SpiderpigOTP(cli.Application):
    @cli.argument(
        "--quiet",
        action="store_true",
        help="Print just the one-time password.",
    )
    @cli.argument(
        "--minimum-expiration",
        type=int,
        default=5,
        help="Minimum expiration time in seconds.  Default is 5 seconds.",
    )
    @cli.argument(
        "--qr",
        action="store_true",
        help="Print a QR code for importing into an authenticator app.",
    )
    def main(self, *extra_args):
        username = utils.get_username()

        # Set SPIDERPIG_DBFILE in the environment so that get_db_session()
        # will work.
        os.environ["SPIDERPIG_DBFILE"] = self.spiderpig_dbfile()

        if self.arguments.minimum_expiration >= OTP_TIMEOUT:
            raise SystemExit(
                f"Minimum expiration time must be less than {OTP_TIMEOUT} seconds"
            )

        with _get_db_session() as session:
            user = get_or_init_dbuser(session, username)
            totp = get_pyotp(user)

            if self.arguments.qr:
                uri = totp.provisioning_uri(
                    name=f"{username}@{socket.getfqdn()}",
                    issuer_name="SpiderPig",
                )
                qr = qrcode.QRCode()
                qr.add_data(uri)
                qr.make()
                qr.print_ascii()
                return

            now = datetime.now().timestamp()
            time_remaining = totp.interval - now % totp.interval
            if time_remaining >= self.arguments.minimum_expiration:
                # Plenty of time!
                offset = 0
            else:
                # Not enough time left, so use the next OTP.
                offset = 1
                time_remaining += totp.interval

            otp = totp.at(now, counter_offset=offset)

            if self.arguments.quiet:
                print(otp)
            else:
                print(f"Login: {utils.get_username()}")
                print(f"Password: {otp}  (Expires in {round(time_remaining)} seconds)")


@cli.command(
    "spiderpig-apiserver",
    help="Run the SpiderPig API server",
    primary_deploy_server_only=True,
)
class SpiderpigAPIServer(cli.Application):
    @cli.argument(
        "--host",
        default="0.0.0.0",
        help="The IP address to listen on.  Default is 0.0.0.0",
    )
    @cli.argument(
        "--port",
        type=int,
        default=8000,
        help="The port to listen on",
    )
    @cli.argument(
        "--dev",
        action="store_true",
        help=f"Enable development mode (Automatic reload of {__file__} (or anything it imports) when changed, open CORS)",
    )
    def main(self, *extra_args):
        if self.arguments.dev:
            # Change to the directory containing this file.  This seems
            # to be required to make uvicorn monitor it for changes.
            os.chdir(os.path.dirname(__file__))

        metrics_dir = self.spiderpig_metrics_dir()
        os.makedirs(metrics_dir, exist_ok=True)
        os.chmod(metrics_dir, 0o770 | stat.S_ISGID)

        env = os.environ.copy()
        env["SPIDERPIG_SCAP_CONFIG"] = utils.string_to_base64_string(
            json.dumps(self.config)
        )
        env["SPIDERPIG_SCAP_FLAGS"] = utils.string_to_base64_string(
            json.dumps(self.format_passthrough_args())
        )

        env.update(
            {
                "SPIDERPIG_DIR": self.spiderpig_dir(),
                "SPIDERPIG_JOB_LOG_DIR": self.spiderpig_joblogdir(),
                "SPIDERPIG_DBFILE": self.spiderpig_dbfile(),
                "SPIDERPIG_SESSION_KEY_FILE": self.spiderpig_session_secret_file(),
                "SPIDERPIG_METRICS_DIR": metrics_dir,
            }
        )
        if self.arguments.dev:
            env["SPIDERPIG_OPEN_CORS"] = "1"

        scap_bin_dir = os.path.dirname(os.path.realpath(sys.argv[0]))
        uvicorn_exe = os.path.join(scap_bin_dir, "uvicorn")

        cmd = [
            uvicorn_exe,
            "--host",
            self.arguments.host,
            "--port",
            str(self.arguments.port),
            # Without a timeout, an open event stream or job log stream stops the shutdown.
            "--timeout-graceful-shutdown",
            "5",
        ]
        if self.arguments.dev:
            cmd.append("--reload")
        cmd.append(f"{__name__}:app")
        subprocess.run(cmd, env=env)


@asynccontextmanager
async def lifespan(app: FastAPI):
    # Copied from cli.Application.run()
    logging.basicConfig(
        level=logging.INFO,
        format=log.CONSOLE_LOG_FORMAT,
        datefmt=log.TIMESTAMP_FORMAT,
        stream=sys.stdout,
    )

    cfg = get_scap_config()

    log.setup_loggers(cfg)

    if uvicorn:
        # Disable uvicorn's access logging, since we do our own
        # logging in access_log_middleware()
        logger = logging.getLogger("uvicorn.access")
        logger.handlers.clear()

    app.state.session_cookie = SessionCookie(get_session_key())

    metrics_file = metrics.MetricsFile(os.environ["SPIDERPIG_METRICS_DIR"])
    metrics_file.remove_stale_data()
    prometheus_client.REGISTRY.register(metrics.FileCollector(metrics_file))

    app.state.broadcaster = Broadcaster(get_events_snapshot)
    broadcaster_task = asyncio.create_task(app.state.broadcaster.run())

    yield

    broadcaster_task.cancel()


app = FastAPI(lifespan=lifespan, openapi_url=None)


#####################
# SUPPORT FUNCTIONS #
#####################


def read_or_initialize_file(filename, initial_value_func) -> str:
    """
    initial_value_func must return a string.
    """
    # This results in openat(AT_FDCWD, filename, O_RDWR|O_CREAT|O_APPEND|O_CLOEXEC, 0666).
    with open(filename, "a+") as f:
        fd = f.fileno()
        # Acquire read lock
        fcntl.lockf(fd, fcntl.LOCK_SH)

        try:
            f.seek(0)
            got = f.read()
            if len(got):
                return got
        finally:
            fcntl.lockf(fd, fcntl.LOCK_UN)
        # Read lock has been released.

        # Acquire exclusive lock to maybe initialize the file.
        fcntl.lockf(fd, fcntl.LOCK_EX)

        try:
            # It is possible that another process has finished
            # initializing the file between the time we released the read lock and acquired
            # the exclusive lock, so check again.
            f.seek(0)
            got = f.read()
            if len(got):
                return got

            # The file is still empty.  Initialize it.
            os.chmod(filename, 0o660)

            got = initial_value_func()
            f.write(got)

            return got

        finally:
            fcntl.lockf(fd, fcntl.LOCK_UN)


def reset_file(filename):
    """
    Truncate the specified file while holding an exclusive lock on it.
    """
    with open(filename, "a+") as f:
        fd = f.fileno()
        fcntl.lockf(fd, fcntl.LOCK_EX)
        try:
            os.ftruncate(fd, 0)
        finally:
            fcntl.lockf(fd, fcntl.LOCK_UN)


def get_session_key() -> str:
    filename = os.getenv("SPIDERPIG_SESSION_KEY_FILE")

    def generate_session_key():
        return os.urandom(32).hex()  # 256 random bits

    return read_or_initialize_file(filename, generate_session_key)


def session_epoch_filename():
    return os.path.join(os.getenv("SPIDERPIG_DIR"), "session-epoch")


def get_current_epoch() -> str:
    def generate_epoch():
        return os.urandom(32).hex()  # 256 random bits

    return read_or_initialize_file(session_epoch_filename(), generate_epoch)


def reset_current_epoch():
    reset_file(session_epoch_filename())


@functools.lru_cache()
def get_scap_config():
    return json.loads(base64.b64decode(os.getenv("SPIDERPIG_SCAP_CONFIG")))


@functools.lru_cache()
def get_scap_flags():
    return json.loads(base64.b64decode(os.getenv("SPIDERPIG_SCAP_FLAGS")))


@functools.lru_cache()
def _get_db_engine(db_filename: str) -> Engine:
    # Using check_same_thread=False allows FastAPI to use the same SQLite database
    # in different threads. This is necessary as one single request could use more
    # than one thread (for example in dependencies).
    # xref: https://fastapi.tiangolo.com/tutorial/sql-databases/#create-an-engine
    return scap.spiderpig.engine(db_filename, connect_args={"check_same_thread": False})


def _get_db_session():
    return Session(_get_db_engine(os.environ["SPIDERPIG_DBFILE"]))


async def get_db_session():
    session = _get_db_session()
    try:
        yield session
    finally:
        session.close()


def guess_login_url(request):
    host_header = request.headers.get("Host")
    if not host_header:
        raise HTTPException(
            status_code=400, detail="HTTP request did not include the Host header"
        )
    host = host_header.split(":")[0]
    if host == "localhost":
        scheme = "http"
    else:
        scheme = "https"
    return f"{scheme}://{host_header}/api/login"


def cas_client(request: Request, next=None) -> cas.CASClientV3:
    service_url = guess_login_url(request)

    if next:
        next = urllib.parse.urlencode({"next": next})
        service_url += f"?{next}"

    server_url = get_scap_config()["spiderpig_auth_server"]
    if not server_url:
        raise Exception(
            "spiderpig_auth_server must be set up scap.cfg for SpiderPig authentication to work"
        )

    # server_url must end with a trailing slash for proper operation.
    if not server_url.endswith("/"):
        server_url += "/"

    return cas.CASClientV3(
        server_url=server_url,
        service_url=service_url,
    )


@functools.lru_cache()
def get_config_groups(setting: str) -> set:
    return set([group.strip() for group in get_scap_config()[setting].splitlines()])


def get_spiderpig_user_groups() -> set:
    return get_config_groups("spiderpig_user_groups")


def get_spiderpig_admin_groups() -> set:
    return get_config_groups("spiderpig_admin_groups")


def user_is_authorized(user_groups) -> bool:
    # Admin users are automatically authorized.
    if set(user_groups).intersection(
        get_spiderpig_user_groups()
    ) or user_in_admin_group(user_groups):
        return True
    return False


def user_in_admin_group(user_groups) -> bool:
    return (
        True if set(user_groups).intersection(get_spiderpig_admin_groups()) else False
    )


# This object is stored in a cookie in the client browser, so don't
# include any secret information in here.
class SessionUser(BaseModel):
    name: str  # The shell username
    groups: List[str]
    fully_authenticated: bool = False

    @property
    def isAdmin(self) -> bool:
        return user_in_admin_group(self.groups)


class NotAuthenticatedException(Exception):
    def __init__(self, need2fa=False, user: SessionUser = None):
        self.need2fa = need2fa
        self.user = user


ROUTE_2FA = "/api/2fa"


# Keep the response in sync with AuthResponse in web/src/api.ts.
@app.exception_handler(NotAuthenticatedException)
async def authn_exception_handler(request: Request, exc: NotAuthenticatedException):
    if exc.need2fa:
        return JSONResponse(
            status_code=401,
            content={
                "code": "need2fa",
                "message": "Please complete 2FA first",
                "url": ROUTE_2FA,
                "user": exc.user.name,
            },
        )

    return JSONResponse(
        status_code=401,
        content={
            "code": "needauth",
            "message": "Please log in first",
            "url": cas_client(request, request.headers.get("Referer")).get_login_url(),
        },
    )


def maybe_get_current_user(request: Request) -> Optional[SessionUser]:
    """
    Returns a SessionUser object which may or may not have completed
    authentication.  Returns None if there is no current user.
    """
    if hasattr(request.state, "user"):
        return request.state.user

    request.state.user = None

    session = request.cookies.get("session")
    data = app.state.session_cookie.decode(session)
    if not data:
        return None
    user = data.get("user")
    if not user:
        return None

    # Discard user information from other epochs.
    if data.get("epoch") != get_current_epoch():
        return None

    res = SessionUser(**user)
    request.state.user = res
    return res


def get_current_user(request: Request) -> SessionUser:
    """
    Returns a fully authenticated SessionUser object, or
    raises NotAuthenticatedException if there is no current user
    or if the current user it not fully authenticated.
    """
    user = maybe_get_current_user(request)

    if not user:
        raise NotAuthenticatedException()
    if not user.fully_authenticated:
        raise NotAuthenticatedException(need2fa=True, user=user)

    return user


def get_admin_user(request: Request) -> SessionUser:
    user = get_current_user(request)
    if user.isAdmin:
        return user
    raise HTTPException(
        status_code=403,
        detail={
            "message": "Admin privileges are required for this operation",
        },
    )


async def get_job_by_id(
    job_id: int, session: Session = Depends(get_db_session, scope="function")
):
    job = Job.get(session, job_id)
    if job is None:
        raise HTTPException(
            status_code=404,
            detail={
                "message": "No such job",
                "job_id": job_id,
            },
        )
    return job


def get_gerrit_session(config: Annotated[dict, Depends(get_scap_config)]):
    return gerrit.GerritSession(url=config["gerrit_url"])


# Keep in sync with web/src/types/Interaction.ts.
def get_parsed_interaction(session, job) -> Optional[dict]:
    i = Interaction.lookup_pending(session, job.id)
    if not i:
        return None
    return {
        # The details can be large, and the job page asks for the job every
        # second, so exclude them here.  Use get_interaction_details() as needed.
        **jsonable_encoder(i, exclude={"details"}),
        "choices": i.choices_parsed,
        "has_details": bool(i.details),
    }


# Keep the link segments in sync with web/src/types/LinkSegment.ts.
def linkify_commit_mesage(commit_message) -> List:
    scap_config = get_scap_config()
    phorge_url = scap_config["phorge_url"]
    gerrit_url = scap_config["gerrit_url"]

    # Extracted and converted from Gerrit's commentlink config.
    LINKDEFS = {
        "phabricator": {
            "match": re.compile('\\bT(\\d+)(#\\d+)?\\b(?![#"]|</a>)'),
            "link": f"{phorge_url}/T\\1\\2",
        },
        "changeid": {
            "match": re.compile("\\b(I[0-9a-f]{7,40})\\b"),
            "link": f"{gerrit_url}q/\\1",
        },
    }

    res = [html.escape(commit_message)]

    index = 0
    while index < len(res):
        current = res[index]
        if not isinstance(current, str):
            index += 1
            continue

        linkAdded = False
        for linksettings in LINKDEFS.values():
            m = linksettings["match"].search(current)
            if m:
                link = {
                    "type": "link",
                    "href": m.expand(linksettings["link"]),
                    "text": m.group(),
                }

                before = current[: m.start()]
                after = current[m.end() :]

                res = res[0:index] + [before, link, after] + res[index + 1 :]

                linkAdded = True
                break

        if not linkAdded:
            index += 1

    return res


def job_queue_name(job: Job) -> Optional[str]:
    """The name of the queue that this job runs in, or None when it has none."""
    try:
        return job.queue
    except UnknownQueue:
        return None


# Keep the change_infos fields in sync with web/src/types/ChangeInfo.ts.
def load_job_data(job: Job) -> dict:
    scap_config = get_scap_config()
    gerrit_url = scap_config["gerrit_url"]
    data = job.extract_data()

    if "change_infos" in data:
        for change_info in data["change_infos"]:
            change_info["linkifiedCommitMsg"] = linkify_commit_mesage(
                change_info["commit_msg"]
            )
            project = change_info["project"]
            branch = change_info["branch"]
            change_info["repoQueryUrl"] = os.path.join(
                gerrit_url,
                "q/" + urllib.parse.quote_plus(f"project:{project}"),
            )
            change_info["branchQueryUrl"] = os.path.join(
                gerrit_url,
                "q/" + urllib.parse.quote_plus(f"project:{project} branch:{branch}"),
            )

    return data


# Keep in sync with web/src/types/JobrunnerStatus.ts.
def get_jobrunner_status(session: Session) -> dict:
    def pid_exists(pid: int) -> bool:
        try:
            os.kill(pid, 0)
            return True
        except ProcessLookupError:
            # No such process
            return False

    status = JobrunnerStatus.get(session)

    if not status or not status.pid or not pid_exists(status.pid):
        return {
            "status": "Jobrunner not running",
            "running_jobs": [],
            "busy_queues": [],
        }

    running_jobs = Job.get_running(session)
    busy_queues = sorted(job.queue for job in running_jobs)

    return {
        "status": "idle" if not running_jobs else "running",
        "running_jobs": [
            {
                "id": job.id,
                "type": job.type,
                "status": job.extract_status(),
                "data": job.extract_data(),
            }
            for job in running_jobs
        ],
        "busy_queues": busy_queues,
    }


def get_errors_digest(session: Session, logs: dict) -> str:
    """Returns a digest that changes when the error logs page should show different data.

    Each change to the logstash poller results or to an error note changes it.
    """
    # Each save of a note sets a new updated_at, and each removal lowers the count.
    notes = session.execute(select(func.count(), func.max(ErrorNote.updated_at))).one()
    state = [logs, list(notes)]
    return hashlib.sha256(json.dumps(state, sort_keys=True).encode()).hexdigest()


def get_stale_error_poll_time(polled_at: Optional[float]) -> Optional[float]:
    """Returns `polled_at` when the last successful logstash poll is too old, or None.

    The poller writes its results every `logstash_poller.POLL_INTERVAL` seconds.  The
    results are too old after four intervals without a write.  A results file without
    "polled_at" is never too old.
    """
    if polled_at is None:
        return None
    if time.time() - polled_at > 4 * logstash_poller.POLL_INTERVAL:
        return polled_at
    return None


def get_events_snapshot() -> dict:
    """Returns the state that the event streams send to clients."""
    with _get_db_session() as session:
        snapshot = {
            "jobrunner": jsonable_encoder(get_jobrunner_status(session)),
            "jobs_digest": Job.digest(session),
            # A job list watches "jobs_digest".  A job page watches only the entry of
            # its own job here, so a change to another job does not make it refetch.
            "unfinished_job_digests": Job.unfinished_digests(session),
        }
        # A bad logstash poller results file must not stop the job events.
        try:
            logs = _read_logstash_errors()
            # Each poll writes a new "polled_at", so it must not change the digest.
            polled_at = logs.pop("polled_at", None)
            snapshot["error_total"] = logs.get("total", 0)
            snapshot["errors_digest"] = get_errors_digest(session, logs)
            snapshot["stale_error_poll_time"] = get_stale_error_poll_time(polled_at)
        except Exception:
            snapshot["error_total"] = None
            snapshot["errors_digest"] = None
            snapshot["stale_error_poll_time"] = None
        return snapshot


def snapshot_lists_job_as_unfinished(job_id: int) -> bool:
    """Returns True when the latest event snapshot lists the job as unfinished."""
    snapshot = app.state.broadcaster.latest_snapshot()
    return snapshot is not None and str(job_id) in snapshot["unfinished_job_digests"]


##########
# ROUTES #
##########


@app.get("/api/events")
async def get_events():
    # See the comment block at the end of get_log() for the explanation
    # of the media_type used here.
    return StreamingResponse(
        app.state.broadcaster.stream(), media_type="application/octet-stream"
    )


@app.get("/api/jobrunner/status")
async def jobrunner_status(
    session: Session = Depends(get_db_session, scope="function"),
):
    return get_jobrunner_status(session)


# Keep in sync with CreatedJob in web/src/api.ts.
@app.post("/api/jobs/train")
async def start_train(
    promotion: TrainPromotion,
    user: Annotated[SessionUser, Depends(get_current_user)],
    session: Session = Depends(get_db_session, scope="function"),
):
    return {
        "message": "Job created",
        "id": promotion.add_job(session=session, user=user.name),
    }


def get_service_catalog() -> Catalog:
    """The deployment config of every service that scap deploys, by name."""
    try:
        return load_catalog(get_scap_config())
    except InvalidDeployServiceConfig as e:
        raise HTTPException(status_code=500, detail={"message": str(e)})


# Keep in sync with Services in web/src/api.ts.
@app.get("/api/services")
async def get_services():
    catalog = get_service_catalog()
    return {"services": sorted(catalog.services), "errors": catalog.errors}


# Keep in sync with ServiceReleases in web/src/api.ts.
# This function is intentionally not marked "async" because it runs helmfile.
@app.get("/api/services/releases")
def get_service_releases(service: str):
    catalog = get_service_catalog()
    if service not in catalog.services:
        raise HTTPException(
            status_code=404,
            detail={
                "message": catalog.errors.get(
                    service, f"'{service}' is not in the service catalog"
                ),
                "service": service,
            },
        )

    config = get_scap_config()
    k8s = kubernetes.K8sRunner(None, logging.getLogger("spiderpig.api"))
    try:
        steps = plan(
            catalog.services[service],
            load_primary_datacenter(config["conftool_state_file"]),
            config["helmfile_deployments_dir"],
            config["k8s_helmfile_diff_context_lines"],
        )
        return {"releases": release_choices(steps, k8s.releases)}
    except (InvalidDeployServiceConfig, kubernetes.HelmfileError) as e:
        raise HTTPException(status_code=500, detail={"message": str(e)})


# Keep in sync with CreatedJob in web/src/api.ts.
@app.post("/api/jobs/deploy-service")
async def start_deploy_service(
    deployment: ServiceDeployment,
    user: Annotated[SessionUser, Depends(get_current_user)],
    session: Session = Depends(get_db_session, scope="function"),
):
    catalog = get_service_catalog()
    if deployment.service in catalog.errors:
        raise HTTPException(
            status_code=400,
            detail={
                "message": catalog.errors[deployment.service],
                "service": deployment.service,
            },
        )
    if deployment.service not in catalog.services:
        raise HTTPException(
            status_code=400,
            detail={
                "message": f"'{deployment.service}' is not in the service catalog",
                "service": deployment.service,
            },
        )

    return {
        "message": "Job created",
        "id": deployment.add_job(session=session, user=user.name),
    }


# Keep the response in sync with CreatedJob in web/src/api.ts.
async def _create_backport_job(
    change_numbers: List[str],
    original_change_urls: List[str],
    user: SessionUser,
    gerritsession: gerrit.GerritSession,
    session: Session,
) -> dict:
    """
    Create a backport job from a list of change numbers.
    Fetches fresh change data from Gerrit and creates the job.
    """
    change_infos = []

    for change_num in change_numbers:
        change = gerritsession.change_detail(change_num).get()
        change_url = os.path.join(gerritsession.url, f"c/{change._number}")

        # Keep in sync with web/src/types/ChangeInfo.ts.
        change_infos.append(
            {
                "number": change._number,
                "project": change.project,
                "branch": change.branch,
                "subject": change.subject,
                "commit_msg": change.revisions[change.current_revision]["commit"][
                    "message"
                ],
                "url": change_url,
            }
        )

    operation = "fake-backport" if get_scap_config()["local_dev_mode"] else "backport"

    job_id = Job.add(
        JobType.BACKPORT,
        session,
        user=user.name,
        command=["scap", operation] + get_scap_flags() + original_change_urls,
        data={"change_infos": change_infos},
    )
    return {
        "message": "Job created",
        "id": job_id,
    }


@app.post("/api/jobs/backport")
async def start_backport(
    change_url: Annotated[
        List[str],
        Query(
            title="A change to backport",
            description="The URL or change number of the change to backport",
        ),
    ],
    user: Annotated[SessionUser, Depends(get_current_user)],
    gerritsession: Annotated[gerrit.GerritSession, Depends(get_gerrit_session)],
    session: Session = Depends(get_db_session, scope="function"),
):
    baddies = []
    change_numbers = []

    # NOTE: 'change_url' is a list
    for url in change_url:
        change_num = gerritsession.change_number_from_url(url)
        if change_num is None:
            baddies.append(url)
            continue
        change_numbers.append(change_num)

    if baddies:
        raise HTTPException(
            status_code=400,
            detail={
                "message": "Invalid change url or number",
                "baddies": baddies,
            },
        )

    return await _create_backport_job(
        change_numbers, change_url, user, gerritsession, session
    )


# Keep in sync with CreatedJob in web/src/api.ts.
@app.post("/api/jobs/{job_id}/retry")
async def retry_job(
    job: Annotated[Job, Depends(get_job_by_id)],
    user: Annotated[SessionUser, Depends(get_current_user)],
    gerritsession: Annotated[gerrit.GerritSession, Depends(get_gerrit_session)],
    session: Session = Depends(get_db_session, scope="function"),
):
    # Ensure the job has finished
    if job.finished_at is None:
        raise HTTPException(
            status_code=400,
            detail={
                "message": "Cannot retry a job that is still running",
                "job_id": job.id,
            },
        )

    if job.type == JobType.BACKPORT:
        return await _retry_backport(job, user, gerritsession, session)

    if job.type == JobType.DEPLOY_SERVICE:
        return _retry_deploy_service(job, user, session)

    raise HTTPException(
        status_code=400,
        detail={
            "message": f"A {job.type.value} job cannot be retried",
            "job_id": job.id,
        },
    )


async def _retry_backport(
    job: Job,
    user: SessionUser,
    gerritsession: gerrit.GerritSession,
    session: Session,
) -> dict:
    change_numbers = [
        info["number"] for info in job.extract_data().get("change_infos", [])
    ]

    if not change_numbers:
        raise HTTPException(
            status_code=400,
            detail={
                "message": "Original job has no change information",
                "job_id": job.id,
            },
        )

    # Convert change numbers to strings for the command line
    change_urls = [str(num) for num in change_numbers]
    return await _create_backport_job(
        change_urls, change_urls, user, gerritsession, session
    )


# Keep the response in sync with CreatedJob in web/src/api.ts.
def _retry_deploy_service(job: Job, user: SessionUser, session: Session) -> dict:
    deployment = ServiceDeployment(**job.extract_data())

    catalog = get_service_catalog()
    if deployment.service in catalog.errors:
        raise HTTPException(
            status_code=400,
            detail={
                "message": catalog.errors[deployment.service],
                "service": deployment.service,
                "job_id": job.id,
            },
        )
    if deployment.service not in catalog.services:
        raise HTTPException(
            status_code=400,
            detail={
                "message": f"'{deployment.service}' is no longer in the service catalog",
                "service": deployment.service,
                "job_id": job.id,
            },
        )

    return {
        "message": "Job created",
        "id": deployment.add_job(session=session, user=user.name),
    }


# Keep in sync with web/src/types/Job.ts.
def prepare_job_for_response(session: Session, job: Job) -> Job:
    """Returns the job with the fields that the web UI reads."""
    interaction = get_parsed_interaction(session, job)
    # Detach the job object from the SQLAlchemy session so that we can
    # safely modify it without the changes being committed back to the
    # database.
    session.expunge(job)
    job.queue_name = job_queue_name(job)
    job.status = job.extract_status()
    job.data = load_job_data(job)
    job.interaction = interaction
    job.command_decoded = " ".join(json.loads(job.command))
    job.running = (
        job.started_at is not None
        and job.finished_at is None
        and job.status["status"] != "orphaned"
    )
    job.orphaned = not job.running and job.status["status"] == "orphaned"
    if job.started_at:
        end = job.finished_at if job.finished_at else time.time()
        job.duration = end - job.started_at
    else:
        job.duration = None
    return job


# Keep in sync with JobList in web/src/api.ts and with web/src/types/Job.ts.
@app.get("/api/jobs")
async def get_jobs(
    session: Session = Depends(get_db_session, scope="function"),
    limit: int = 10,
    skip: Optional[int] = 0,
    type: Optional[JobType] = None,
):
    jobs = Job.get_jobs(session, limit, skip, type)

    return {
        "jobs": [prepare_job_for_response(session, job) for job in jobs],
    }


# Keep in sync with JobInfo in web/src/api.ts and with web/src/types/Job.ts.
@app.get("/api/jobs/{job_id}")
async def get_job(
    job: Annotated[Job, Depends(get_job_by_id)],
    session: Session = Depends(get_db_session, scope="function"),
):
    return {
        "job": prepare_job_for_response(session, job),
    }


@app.post("/api/jobs/{job_id}/interact/{interaction_id}")
async def interact(
    job: Annotated[Job, Depends(get_job_by_id)],
    interaction_id: int,
    response: Annotated[str, Body()],
    user: Annotated[SessionUser, Depends(get_current_user)],
    session: Session = Depends(get_db_session, scope="function"),
):
    i = Interaction.lookup_pending(session, job.id)
    if i is None or i.id != interaction_id:
        raise HTTPException(
            status_code=404,
            detail={
                "message": "No pending interactions",
                "job_id": job.id,
                "interaction_id": interaction_id,
            },
        )

    try:
        i.respond(session, user.name, response)
    except AlreadyResponded:
        raise HTTPException(
            status_code=409,
            detail={
                "message": "Interaction already responded to",
                "job_id": job.id,
                "interaction_id": interaction_id,
                "responded_by": i.responded_by,
                "response": i.response,
            },
        )

    return {
        "message": "Response stored",
        "job_id": job.id,
        "interaction_id": interaction_id,
    }


# Keep in sync with getInteractionDetails() in web/src/api.ts.
@app.get("/api/jobs/{job_id}/interact/{interaction_id}/details")
async def get_interaction_details(
    job: Annotated[Job, Depends(get_job_by_id)],
    interaction_id: int,
    session: Session = Depends(get_db_session, scope="function"),
):
    i = Interaction.lookup_pending(session, job.id)
    if i is None or i.id != interaction_id:
        raise HTTPException(
            status_code=404,
            detail={
                "message": "No pending interactions",
                "job_id": job.id,
                "interaction_id": interaction_id,
            },
        )

    return {"details": i.details}


@app.get("/api/jobs/{job_id}/log")
async def get_log(
    job_id: int,
    include_sensitive: bool = False,
    resume_record: Annotated[int, Query(ge=0)] = 0,
):
    with _get_db_session() as session:
        # Validate the job_id
        await get_job_by_id(job_id, session)

    def toRecord(record: dict) -> str:
        return json.dumps(record) + "\n"

    async def log_streamer():
        polling_interval = 1  # seconds
        recno = resume_record

        logfile = os.path.join(
            os.environ["SPIDERPIG_JOB_LOG_DIR"], f"{job_id}.log.jsonl"
        )

        yield toRecord({"type": "connected", "recno": recno})

        # Wait for the logfile to appear
        notified_waiting = False
        while True:
            if os.path.exists(logfile):
                break
            if not notified_waiting:
                yield toRecord({"type": "waitingForLogfile", "recno": recno})
                notified_waiting = True
            await asyncio.sleep(polling_interval)
        # Logfile has appeared.

        last_yield_was_hidden = False
        with open(logfile) as f:
            skipped_records = 0
            while skipped_records < recno:
                if not f.readline():
                    break
                skipped_records += 1
            recno = skipped_records

            while True:
                got = f.readline()
                if got:
                    recno += 1
                    payload = json.loads(got)["payload"]
                    type = payload["type"]
                    if type == "line":
                        if payload.get("sensitive") and not include_sensitive:
                            if not last_yield_was_hidden:
                                yield toRecord(
                                    {
                                        "type": "line",
                                        "line": "<sensitive information hidden>",
                                        "sensitive": True,
                                        "recno": recno,
                                    }
                                )
                            last_yield_was_hidden = True
                        else:
                            yield toRecord(
                                {
                                    "type": "line",
                                    "line": payload["line"],
                                    "recno": recno,
                                }
                            )
                            last_yield_was_hidden = False
                    elif type == "response":
                        payload["recno"] = recno
                        yield toRecord(payload)

                    continue
                # Reach here if there's no more input available at this time, but there might be more later.

                if not snapshot_lists_job_as_unfinished(job_id):
                    with _get_db_session() as session:
                        job = await get_job_by_id(job_id, session)
                    if job.finished_at:
                        yield toRecord({"type": "EOF", "recno": recno})
                        return

                await asyncio.sleep(polling_interval)

    # media_type sets the Content-Type header. Though the response is actually
    # application/jsonl, we use application/octet-stream since that's the only
    # content-type that the proxy servers will accept without doing weird things
    # to the transmission (such as collecting all the chunks before transmitting
    # to the browser) (T397097).
    return StreamingResponse(log_streamer(), media_type="application/octet-stream")


@app.post("/api/jobs/{job_id}/signal/{type}")
async def signal_job(
    type: str,
    job: Annotated[Job, Depends(get_job_by_id)],
    user: Annotated[SessionUser, Depends(get_current_user)],
    session: Session = Depends(get_db_session, scope="function"),
):
    if type not in Interruption.SIGNAL_TYPES:
        raise HTTPException(
            status_code=400,
            detail={
                "message": f"Invalid signal type. Must be one of: {', '.join(Interruption.SIGNAL_TYPES)}",
                "signal_type": type,
            },
        )

    job.signal(session, user.name, type)
    return {
        "message": "Interrupted",
        "job_id": job.id,
    }


def _read_logstash_errors():
    log_file = os.path.join(os.environ["SPIDERPIG_DIR"], logstash_poller.LOG_FILE)
    try:
        with open(log_file, "r") as f:
            logs = json.load(f)
    except FileNotFoundError:
        return {}
    return logs


# Keep in sync with ErrorLogs in web/src/api.ts.
@app.get("/api/monitoring/logs/mediawiki")
async def get_errors(session: Session = Depends(get_db_session, scope="function")):
    logs = _read_logstash_errors()
    if not logs:
        return {"message": "No log data - creation may be pending", "log": {}}

    errors = logs["errors"]
    notes = ErrorNote.all_by_message(session)

    for message, error in errors.items():
        note = notes.get(message)
        if note:
            error["note"] = {
                "text": note.note,
                "linkified": linkify_commit_mesage(note.note),
                "user": note.user,
                "updatedAt": note.updated_at,
            }

    return {"message": "Logs retrieved", "log": errors}


@app.post("/api/monitoring/logs/mediawiki/note")
async def set_error_note(
    update: ErrorNoteUpdate,
    user: Annotated[SessionUser, Depends(get_current_user)],
    session: Session = Depends(get_db_session, scope="function"),
):
    if update.note:
        ErrorNote.save(session, update.message, update.note, user.name)
        return {"message": "Note saved"}

    ErrorNote.remove(session, update.message)
    return {"message": "Note removed"}


# Retrieve the current state of MediaWiki train.
@app.get("/api/train/status")
async def train_status(
    config: Annotated[dict, Depends(get_scap_config)],
) -> TrainStatus:
    return TrainStatus.from_info(train.fetch_remote_train_info(config))


# This function is intentionally not marked "async" due to the blocking
# io that happens when querying Gerrit.
# Keep in sync with GerritChange in web/src/api.ts.
@app.get("/api/searchPatch")
def searchPatch(
    gerritsession: Annotated[gerrit.GerritSession, Depends(get_gerrit_session)],
    changeNumOrUrl: str,
):
    change_num = gerritsession.change_number_from_url(changeNumOrUrl)
    if change_num is None:
        return []

    try:
        return gerritsession.changes().query(f"change:{change_num}", 1)
    except Exception:
        return []


###########
# METRICS #
###########


# This function is intentionally not marked "async" due to the blocking
# io that happens when the collector reads the metrics file.
@app.get("/metrics")
def get_metrics(request: Request):
    encoder, content_type = prometheus_client.exposition.choose_encoder(
        request.headers.get("Accept")
    )
    return Response(encoder(prometheus_client.REGISTRY), media_type=content_type)


#####################
# AUTH RELATED CODE #
#####################
# Also see require_user in the Middleware section near the end of this file


def set_session_cookie_on_response(resp: Response, user: SessionUser):
    data = (
        {
            "user": user.model_dump(),
            "epoch": get_current_epoch(),
        }
        if user
        else None
    )
    app.state.session_cookie.set_session_cookie_on_response(
        resp,
        data,
    )


# This function is intentionally not marked "async" due to the blocking
# io that happens in `verify_ticket()`.
@app.get("/api/login")
def login(
    request: Request,
    next: Optional[str] = None,
    ticket: Optional[str] = None,
):
    """
    A CAS server will redirect the browser to this route when the user
    has completed login into the auth server. The redirect will include a
    single-use ticket that we validate here.

    The reference to this route comes from guess_login_url.
    """
    if not ticket:
        logging.info("/api/login: No ticket was supplied")
        raise NotAuthenticatedException()

    # The call to verify_ticket() will take the ticket and make a request
    # to the auth server to validate it.  If validated, the username and
    # attributes are returned.
    username, attributes, _ = cas_client(request, next).verify_ticket(ticket)

    if not username:
        logging.info("/api/login: cas_client.verify_ticket() returned None")
        raise NotAuthenticatedException()

    uid = attributes.get("uid")
    if not uid:
        logging.info(
            "/api/login: user attributes missing uid field. Attributes seen: {attributes}"
        )
        raise NotAuthenticatedException()

    # From here on, the username is the shell username (uid)
    username = uid
    groups = attributes.get("memberOf")
    if groups is None:
        groups = []
    if isinstance(groups, str):
        groups = [groups]

    logging.info(f"/api/login: user {uid} validated")

    user = SessionUser(name=username, groups=groups)

    resp = RedirectResponse(next or "/")
    set_session_cookie_on_response(resp, user)
    return resp


# Keep the responses in sync with AuthResponse in web/src/api.ts.
@app.post(ROUTE_2FA)
async def login2(
    otp: Annotated[str, Body()],
    request: Request,
    user: Annotated[Optional[SessionUser], Depends(maybe_get_current_user)],
    session: Session = Depends(get_db_session, scope="function"),
):
    """
    This route is for performing 2FA.
    """
    if not user:
        raise NotAuthenticatedException()

    if user.fully_authenticated:
        return {"code": "ok", "message": "2FA already completed", "user": user.name}

    dbuser = get_or_init_dbuser(session, user.name)
    auth_logger = logging.getLogger("spiderpig.auth")

    def auth_warn(msg, action, event_type, reason, spiderpig_extra):
        auth_logger.warning(
            msg,
            user.name,
            extra={
                "event": {
                    "action": action,
                    "category": ["authentication"],
                    "type": [event_type],
                    "outcome": "failure",
                    "reason": reason,
                },
                "source": {
                    "ip": request.client.host,
                },
                "user": {"name": user.name},
                "spiderpig": spiderpig_extra,
            },
        )

    lock_remaining_seconds = dbuser.check_and_maybe_clear_2fa_lock(session)
    if lock_remaining_seconds:
        auth_warn(
            "Blocked OTP attempt for locked user %s",
            "2fa_locked_attempt",
            "denied",
            "locked",
            {"lock_remaining_seconds": lock_remaining_seconds},
        )
        return JSONResponse(
            status_code=429,
            content={
                "code": "rate_limited",
                "message": "Too many invalid OTP attempts. Try again later.",
                "user": user.name,
            },
        )

    if not validate_otp(dbuser, otp):
        locked, lock_remaining_seconds, newly_locked = dbuser.register_2fa_failure(
            session,
            failure_window_seconds=TWO_FA_FAILURE_WINDOW_SECONDS,
            max_failures=MAX_2FA_FAILURES,
            lockout_seconds=TWO_FA_LOCKOUT_SECONDS,
        )
        if locked and not newly_locked:
            auth_warn(
                "Blocked OTP attempt for locked user %s",
                "2fa_locked_attempt",
                "denied",
                "locked",
                {"lock_remaining_seconds": lock_remaining_seconds},
            )
            return JSONResponse(
                status_code=429,
                content={
                    "code": "rate_limited",
                    "message": "Too many invalid OTP attempts. Try again later.",
                    "user": user.name,
                },
            )

        auth_warn(
            "Invalid OTP for user %s",
            "2fa_invalid_otp",
            "denied",
            "invalid_otp",
            {"failed_2fa_attempts": dbuser.failed_2fa_attempts, "locked": locked},
        )
        if newly_locked:
            auth_warn(
                "2FA lockout started for user %s",
                "2fa_lockout_started",
                "change",
                "invalid_otp_threshold",
                {
                    "failed_2fa_attempts": dbuser.failed_2fa_attempts,
                    "locked_until": dbuser.locked_until,
                },
            )
            return JSONResponse(
                status_code=429,
                content={
                    "code": "rate_limited",
                    "message": "Too many invalid OTP attempts. Try again later.",
                    "user": user.name,
                },
            )

        return JSONResponse(
            status_code=400,
            content={"code": "invalid", "message": "Invalid OTP", "user": user.name},
        )
    # Success
    dbuser.update_last_2fa_code(session, otp)

    user.fully_authenticated = True
    resp = JSONResponse({"code": "ok", "message": "2FA completed", "user": user.name})
    set_session_cookie_on_response(resp, user)
    return resp


def getSSOLogoutUrl(request: Request) -> str:
    cli = cas_client(request, request.headers.get("Referer"))

    return cli.get_logout_url(cli.service_url)


# Keep in sync with logoutCommon() in web/src/api.ts.
@app.post("/api/logout")
async def logout(
    request: Request,
    user: Annotated[Optional[SessionUser], Depends(maybe_get_current_user)],
):
    SSOLogoutUrl = getSSOLogoutUrl(request)

    if not user:
        return {
            "message": "Already logged out",
            "SSOLogoutUrl": SSOLogoutUrl,
        }

    resp = JSONResponse(
        {
            "message": "Logged out",
            "SSOLogoutUrl": SSOLogoutUrl,
        }
    )
    # Discard knowledge about the current user.
    set_session_cookie_on_response(resp, None)
    return resp


# Keep in sync with logoutCommon() in web/src/api.ts.
@app.post("/api/logoutAll")
async def logoutAll(
    request: Request, user: Annotated[SessionUser, Depends(get_admin_user)]
):
    # Mass logout is achieved by terminating the current session epoch.
    # The epoch information will be freshly created the next time it is
    # accessed.
    reset_current_epoch()

    SSOLogoutUrl = getSSOLogoutUrl(request)

    return {
        "message": "All login sessions have been invalidated",
        "SSOLogoutUrl": SSOLogoutUrl,
    }


# Keep in sync with WhoAmI in web/src/api.ts.
@app.get("/api/whoami")
async def whoami(
    request: Request,
    user: Annotated[Optional[SessionUser], Depends(maybe_get_current_user)],
):
    if user:
        return {
            "user": user.name,
            "fully_authenticated": user.fully_authenticated,
            "groups": user.groups,
            "isAuthorized": user_is_authorized(user.groups),
            "isAdmin": user.isAdmin,
            "otpHost": socket.getfqdn(),
        }

    return {
        "user": None,
        "loginUrl": cas_client(request).get_login_url(),
    }


################
# Web UI stuff #
################

web_dir = os.path.join(os.path.dirname(__file__), "../../web")
dist_dir = os.path.join(web_dir, "dist")
assets_dir = os.path.join(dist_dir, "assets")
index_html = os.path.join(dist_dir, "index.html")
favicon = os.path.join(dist_dir, "favicon.ico")

# This conditional is here to allow this module to be imported
# during tests.
if os.path.isdir(assets_dir):
    app.mount("/assets", StaticFiles(directory=assets_dir))


@app.get("/favicon.ico")
async def get_favicon():
    return FileResponse(favicon)


# The following routes correspond to Vue routes established in router.js.
# tests/scap/test_spiderpig_routes.py compares the two lists.
@app.get("/")
@app.get("/admin")
@app.get("/login")
@app.get("/jobs/{job_id}")
@app.get("/notauthorized")
@app.get("/mediawiki/backport")
@app.get("/mediawiki/train")
@app.get("/mediawiki/logs")
@app.get("/service/deploy")
async def index_page():
    return FileResponse(index_html, headers={"Cache-Control": "no-cache"})


##############
# Middleware #
##############

# When processing an HTTP request, middlewares are processed in the reverse
# order of their definitions. xref: https://github.com/fastapi/fastapi/issues/4746
# Therefore all middleware stuff is together in this section of the file to avoid
# confusion


# This middleware is processed last
@app.middleware("http")
async def require_user(request: Request, call_next):
    user = maybe_get_current_user(request)

    # Routes outside of the /api/ space are presumed to be user interface
    # routes are therefore not protected.
    if not request.url.path.startswith("/api/") or request.url.path in (
        # These routes do not _require_ a current user.
        "/api/login",
        "/api/logout",
        "/api/whoami",
    ):
        return await call_next(request)

    # Beyond here, at least a partially authenticated user is required.
    if not user:
        return await authn_exception_handler(request, NotAuthenticatedException())

    if request.url.path == ROUTE_2FA:
        return await call_next(request)

    # All remaining api routes require a fully authenticated user.
    if not user.fully_authenticated:
        return await authn_exception_handler(
            request, NotAuthenticatedException(need2fa=True, user=user)
        )

    # Beyond here we have a fully authenticated user.
    # Though fully authenticated, the user may not be authorized to use SpiderPig.
    # We validate that here.
    if not user_is_authorized(user.groups):
        return JSONResponse(
            status_code=403,
            content={
                "code": "unauthorized",
                "message": "You are not authorized to perform this action",
            },
        )

    return await call_next(request)


@app.middleware("http")
async def add_cache_control_header(request: Request, call_next):
    response = await call_next(request)
    # Ensure that responses to API requests are not cached by proxies.
    if request.url.path.startswith("/api/"):
        response.headers["Cache-Control"] = "no-cache"
    return response


# CORSMiddleware must be processed before require_user(), therefore it must be
# added after require_user() is defined, since middlewares are processed in reverse order
# of their definitions.
if os.getenv("SPIDERPIG_OPEN_CORS"):
    app.add_middleware(
        CORSMiddleware,
        allow_origins=["http://localhost:5173"],
        allow_headers=["authorization"],
        allow_methods=["GET", "POST"],
        allow_credentials=True,
    )


@app.middleware("http")
async def access_log_middleware(request: Request, call_next):
    request_id = str(uuid.uuid4())

    response = await call_next(request)
    response.headers["X-Request-ID"] = request_id

    user = maybe_get_current_user(request)
    user_roles = []
    if user:
        if user_is_authorized(user.groups):
            user_roles.append("authorized")
        if user.isAdmin:
            user_roles.append("admin")
        if user.fully_authenticated:
            user_roles.append("fully_authenticated")

    logger = logging.getLogger("spiderpig.access")
    http_version = request.scope.get("http_version", "1.0")
    msg = f'{request.client.host} {user.name if user else "-"} "{request.method} {request.url.path} HTTP/{http_version}" {response.status_code}'
    logger.info(
        msg,
        extra={
            "http": {
                "request": {
                    "id": request_id,
                    "method": request.method,
                    "referrer": request.headers.get("Referer"),
                },
                "response": {
                    "status_code": response.status_code,
                },
                "version": http_version,
            },
            "source": {
                "ip": request.client.host,
            },
            "url": {
                "original": request.url.path,
            },
            "user": {
                "name": user.name if user else None,
                "roles": user_roles,
            },
            "user_agent": {
                "original": request.headers.get("User-Agent"),
            },
        },
    )

    return response


# This middleware is processed first, so it also measures the requests that
# require_user() rejects. Leave out the job log. A request for it streams
# until a proxy closes it, and these long durations distort the histograms.
Instrumentator(
    excluded_handlers=[r"^/metrics$", r"^/api/jobs/\{job_id\}/log$", r"^/assets"]
).instrument(app)
