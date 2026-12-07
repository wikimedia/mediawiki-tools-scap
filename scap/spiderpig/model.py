import enum
import hashlib
import json
import logging
import os
import re
import time
from contextlib import contextmanager

from typing import Dict, List, Optional, Set, Tuple
from pydantic import (
    BaseModel,
    ConfigDict,
    Field,
    field_validator,
)
from pydantic.alias_generators import to_camel
from sqlalchemy import ForeignKey, select, delete, text, null, func, Enum
from sqlalchemy.ext.hybrid import hybrid_property
from sqlalchemy.orm import DeclarativeBase, Mapped, mapped_column, Session
from alembic.autogenerate import produce_migrations
from alembic.migration import MigrationContext
from alembic.operations import Operations
from alembic.operations.ops import ModifyTableOps

from scap import train
from scap.utils import BRANCH_RE


class BasePydantic(BaseModel):
    """
    BasePydantic should be used for models that are not database backed
    (non-ORM).
    """

    model_config = ConfigDict(
        alias_generator=to_camel,
        populate_by_name=True,
        from_attributes=True,
    )


class Base(DeclarativeBase):
    """
    Base should be used for database backed models (ORMs).
    """

    pass


class User(Base):
    __tablename__ = "user"

    name: Mapped[str] = mapped_column(primary_key=True)
    otp_seed: Mapped[str]
    last_2fa_time: Mapped[Optional[int]]
    last_2fa_code: Mapped[Optional[str]]
    failed_2fa_attempts: Mapped[int] = mapped_column(default=0, server_default="0")
    first_2fa_failure_at: Mapped[Optional[int]]
    locked_until: Mapped[Optional[int]]

    @classmethod
    def get(self, session: Session, name: str) -> Optional["User"]:
        return session.scalar(select(User).where(User.name == name))

    @classmethod
    def add(self, session: Session, name: str, otp_seed: str) -> "User":
        """
        The caller is assumed to have already verified that a user
        with the given name does not already exist in the database.

        This method starts and ends a transaction.
        """
        user = User(name=name, otp_seed=otp_seed)
        session.execute(text("BEGIN IMMEDIATE"))
        session.add(user)
        session.commit()
        return user

    def update_last_2fa_code(self, session: Session, last_2fa_code: str):
        """
        Called when a user successfully authenticates with a 2FA code.
        This method commits.
        """
        self.last_2fa_time = int(time.time())
        self.last_2fa_code = last_2fa_code
        self._reset_2fa_lock_state()
        session.commit()

    def register_2fa_failure(
        self,
        session: Session,
        failure_window_seconds: int,
        max_failures: int,
        lockout_seconds: int,
    ) -> tuple[bool, Optional[int], bool]:
        """
        Record a failed 2FA attempt.

        Returns a tuple of:
          - locked: whether the account is currently locked
          - lock_remaining_seconds: remaining lock time, if locked
          - newly_locked: whether this call started the lockout

        This method starts and ends a transaction.
        """
        session.execute(text("BEGIN IMMEDIATE"))
        session.refresh(self)
        now = int(time.time())

        lock_remaining_seconds = None
        if self.locked_until:
            lock_remaining_seconds = self.locked_until - now
            if lock_remaining_seconds <= 0:
                # Prior lockout period has expired. Clear lock state and
                # continue with recording the new failure.
                self._reset_2fa_lock_state()
                lock_remaining_seconds = None

        if lock_remaining_seconds:
            # Already locked out.
            session.rollback()
            return True, lock_remaining_seconds, False

        if (
            self.first_2fa_failure_at is None
            or now - self.first_2fa_failure_at > failure_window_seconds
        ):
            # First (recent) offense
            self.first_2fa_failure_at = now
            self.failed_2fa_attempts = 1
        else:
            self.failed_2fa_attempts += 1

        newly_locked = False
        if self.failed_2fa_attempts >= max_failures:
            newly_locked = True
            self.locked_until = now + lockout_seconds

        session.commit()
        if self.locked_until and now < self.locked_until:
            return True, int(self.locked_until - now), newly_locked

        return False, None, False

    def check_and_maybe_clear_2fa_lock(self, session: Session) -> Optional[int]:
        """
        Return the number of seconds remaining in the lockout period, or None if not locked.

        This function may commit.
        """
        if not self.locked_until:
            return None
        remaining = int(self.locked_until - time.time())
        if remaining <= 0:
            # Lock period expired
            self._reset_2fa_lock_state()
            session.commit()
            return None
        return remaining

    def _reset_2fa_lock_state(self):
        self.failed_2fa_attempts = 0
        self.first_2fa_failure_at = None
        self.locked_until = None


class JobrunnerStatus(Base):
    __tablename__ = "jobrunner_status"

    id: Mapped[int] = mapped_column(primary_key=True)
    pid: Mapped[Optional[int]]

    @classmethod
    def get(self, session: Session) -> Optional["JobrunnerStatus"]:
        return session.scalar(select(JobrunnerStatus))

    @classmethod
    def set_pid(self, session: Session, pid: Optional[int]):
        """Records the jobrunner process, or None when it stops.

        This method commits.
        """
        session.execute(delete(JobrunnerStatus))
        session.add(JobrunnerStatus(pid=pid))
        session.commit()


class AlreadyFinished(Exception):
    pass


class UnknownQueue(Exception):
    pass


class JobType(enum.Enum):
    BACKPORT = "backport"
    TRAIN = "train"
    DEPLOY_SERVICE = "deploy-service"


# The jobrunner runs one job at a time in each queue.  Jobs in different queues
# can run at the same time.
MEDIAWIKI_QUEUE = "mediawiki"
SERVICE_QUEUE_PREFIX = "service:"


class Job(Base):
    __tablename__ = "job"

    id: Mapped[int] = mapped_column(primary_key=True)
    type: Mapped[JobType] = mapped_column(
        Enum(JobType, length=50),
        server_default="BACKPORT",
        nullable=False,
    )
    user: Mapped[str]
    command: Mapped[str]  # Expected to be a JSON-encoded list.
    queued_at: Mapped[float] = mapped_column(default=time.time)
    started_at: Mapped[Optional[float]]
    # The event snapshot looks up the unfinished jobs each second.
    finished_at: Mapped[Optional[float]] = mapped_column(index=True)
    exit_status: Mapped[Optional[int]]
    status: Mapped[Optional[str]]
    data: Mapped[Optional[str]]  # Optional auxiliary information in JSON format

    @classmethod
    def add(
        cls, type: JobType, session, user: str, command: List[str], data=None
    ) -> int:
        """Create a new Job record and add it to the database.

        :returns: The job id
        """
        job = Job(
            type=type, user=user, command=json.dumps(command), data=json.dumps(data)
        )
        session.execute(text("BEGIN IMMEDIATE"))
        session.add(job)
        session.commit()
        return job.id

    @classmethod
    def get(cls, session, job_id) -> Optional["Job"]:
        return session.scalar(select(Job).where(Job.id == job_id))

    @classmethod
    def get_jobs(
        cls,
        session,
        limit: int,
        skip: int,
        type: Optional["JobType"] = None,
    ) -> List["Job"]:
        stmt = select(Job).order_by(Job.id.desc())
        if type is not None:
            stmt = stmt.where(Job.type == type)
        return list(session.scalars(stmt.limit(limit).offset(skip)))

    @classmethod
    def get_running(cls, session) -> List["Job"]:
        """Return a list of jobs that have started and but not finished, oldest first."""
        stmt = (
            select(Job)
            .where(Job.started_at != null(), Job.finished_at == null())
            .order_by(Job.id)
        )
        return list(session.scalars(stmt))

    @classmethod
    def unfinished_digests(cls, session) -> Dict[str, str]:
        """Returns a digest of each unfinished job, keyed by the id of the job.

        The digest of a job changes with each change to the job or to one of its
        interactions.
        """
        interactions: Dict[int, list] = {}
        for row in session.execute(
            select(Interaction.__table__).order_by(Interaction.id)
        ):
            interactions.setdefault(row.job_id, []).append(list(row))

        unfinished = select(Job.__table__).where(Job.finished_at == null())
        return {
            str(row.id): hashlib.sha256(
                json.dumps(
                    [list(row), interactions.get(row.id, [])], default=str
                ).encode()
            ).hexdigest()
            for row in session.execute(unfinished)
        }

    @classmethod
    def digest(cls, session) -> str:
        """Returns a digest that changes when a job list should show different data.

        A new job arriving and each change to an unfinished job (including
        becoming finished) results in a change to the digest.
        """
        state = [
            session.scalar(select(func.max(Job.id))),
            cls.unfinished_digests(session),
        ]
        return hashlib.sha256(json.dumps(state, sort_keys=True).encode()).hexdigest()

    @property
    def queue(self) -> str:
        """
        The name of the queue that this job runs in.

        Backports and train operations share a queue.
        Each service has a queue of its own.
        """
        if self.type in (JobType.BACKPORT, JobType.TRAIN):
            return MEDIAWIKI_QUEUE

        if self.type == JobType.DEPLOY_SERVICE:
            service = self.extract_data().get("service")
            if not service:
                raise UnknownQueue(
                    f"job {self.id} is a {self.type.value} job, but its data does"
                    " not name a service"
                )
            return SERVICE_QUEUE_PREFIX + service

        raise UnknownQueue(f"job {self.id} has type {self.type}, which has no queue")

    @classmethod
    def pop(cls, session, busy_queues: Set[str]) -> Optional["Job"]:
        """
        Return the next eligible job to run, if any.

        A job is eligible when it hasn't been started yet and its queue
        is not in `busy_queues`.

        This method starts and ends a transaction.
        """
        # This must executed as an atomic read-modify-write operation.
        # We use BEGIN IMMEDIATE to serialize concurrent processes.
        #   xref: https://www.sqlite.org/lang_transaction.html
        session.execute(text("BEGIN IMMEDIATE"))
        stmt = select(Job).where(Job.started_at == null()).order_by(Job.id)
        for job in session.scalars(stmt).all():
            if job.queue in busy_queues:
                continue

            # Claim the job by setting started_at
            job.started_at = time.time()
            session.commit()
            return job

        session.rollback()
        return

    def signal(self, session: Session, user: str, type: str):
        """
        This method starts and ends a transaction.
        """
        session.execute(text("BEGIN IMMEDIATE"))
        session.refresh(self)
        if self.finished_at:
            session.rollback()
            raise AlreadyFinished(
                f"Job {self.id} cannot be signalled because it has already finished"
            )

        Interruption.add(session, self.id, user, type)
        session.commit()

    def extract_data(self) -> dict:
        """
        The auxiliary information of this job.  Empty when there is none.
        """
        data = json.loads(self.data) if self.data else None
        return data or {}

    # Keep in sync with web/src/types/JobStatus.ts.
    def extract_status(self) -> dict:
        if not self.status:
            return {"status": None, "progress": None}
        try:
            return json.loads(self.status)
        except json.decoder.JSONDecodeError:
            # Assume old style status which was a plain string
            return {"status": self.status, "progress": None}

    @contextmanager
    def _status_update(self, session: Session):
        """
        This method starts and ends a transaction.
        """
        session.execute(text("BEGIN IMMEDIATE"))
        session.refresh(self)
        rec = self.extract_status()
        try:
            yield rec
        except Exception:
            session.rollback()
            raise
        self.status = json.dumps(rec)
        session.commit()

    def set_status(self, session: Session, status: Optional[str]):
        """
        Note: set_status clears out progress information.

        This method starts and ends a transaction.
        """

        with self._status_update(session) as rec:
            rec["status"] = status
            rec["progress"] = None

    def set_progress(self, session: Session, data: Optional[dict]):
        """
        This method starts and ends a transaction.
        """

        with self._status_update(session) as rec:
            rec["progress"] = data

    def finish(self, session: Session, exit_status: Optional[int]):
        """
        This method starts and ends a transaction.
        """
        session.execute(text("BEGIN IMMEDIATE"))
        self.exit_status = exit_status
        self.finished_at = time.time()

        # Clean up any unprocessed interactions and interruptions
        session.execute(delete(Interaction).where(Interaction.job_id == self.id))
        session.execute(delete(Interruption).where(Interruption.job_id == self.id))
        session.commit()


class Interruption(Base):
    __tablename__ = "interruption"

    id: Mapped[int] = mapped_column(primary_key=True)
    job_id: Mapped[int] = mapped_column(ForeignKey("job.id"))
    created_at: Mapped[float] = mapped_column(default=time.time)
    user: Mapped[str]
    type: Mapped[str]  # "kill" or "interrupt"

    SIGNAL_TYPES = ["kill", "interrupt"]

    @classmethod
    def add(cls, session: Session, job_id: int, user: str, type: str):
        """
        Adds a new Interruption to the session.

        Does NOT commit.
        """
        assert type in cls.SIGNAL_TYPES
        session.add(Interruption(job_id=job_id, user=user, type=type))

    @classmethod
    def peek(cls, session: Session, job_id: int) -> Optional["Interruption"]:
        return session.scalar(
            select(Interruption)
            .where(Interruption.job_id == job_id)
            .order_by(Interruption.id)
            .limit(1)
        )

    @classmethod
    def pop(cls, session: Session, job_id: int) -> Optional["Interruption"]:
        """
        Removes and returns the next unprocessed interuption, if any.

        This method starts and ends a transaction.
        """
        session.execute(text("BEGIN IMMEDIATE"))
        i = Interruption.peek(session, job_id)
        if not i:
            session.rollback()
            return
        session.delete(i)
        session.commit()
        return i


class AlreadyResponded(Exception):
    pass


# Keep in sync with web/src/types/Interaction.ts.
class Interaction(Base):
    __tablename__ = "interaction"
    __table_args__ = {"sqlite_autoincrement": True}

    id: Mapped[int] = mapped_column(primary_key=True)
    job_id: Mapped[int] = mapped_column(ForeignKey("job.id"))

    type: Mapped[str]  # "input_line" or "choices"
    prompt: Mapped[str]

    choices: Mapped[Optional[str]]  # JSON-encoded list, only set when type == "choices"
    default: Mapped[Optional[str]]
    details: Mapped[Optional[str]]
    details_title: Mapped[Optional[str]]

    responded_by: Mapped[Optional[str]]
    response: Mapped[Optional[str]]

    created_at: Mapped[Optional[float]] = mapped_column(default=time.time)
    reminded_at: Mapped[Optional[float]]

    @hybrid_property
    def choices_parsed(self) -> dict:
        if self.type == "choices":
            return json.loads(self.choices)
        return {}

    @classmethod
    def register(
        self,
        session: Session,
        job_id: int,
        type: str,
        prompt: str,
        choices: Optional[List[str]] = None,
        default: Optional[str] = None,
        details: Optional[str] = None,
        details_title: Optional[str] = None,
    ):
        i = Interaction(
            job_id=job_id,
            type=type,
            prompt=prompt,
            choices=json.dumps(choices) if choices else None,
            default=default,
            details=details,
            details_title=details_title,
        )
        session.add(i)
        session.commit()

    @classmethod
    def lookup_pending(self, session: Session, job_id: int) -> Optional["Interaction"]:
        """
        Locate a non-responded-to interaction for the specified job id.
        """
        stmt = (
            select(Interaction)
            .where(Interaction.job_id == job_id)
            .where(Interaction.response == null())
            .limit(1)
        )
        return session.scalar(stmt)

    @classmethod
    def clear(self, session: Session, job_id: int) -> None:
        """
        Delete all interactions for the specified job id.
        """
        session.execute(text("BEGIN IMMEDIATE"))
        session.execute(delete(Interaction).where(Interaction.job_id == job_id))
        session.commit()

    @classmethod
    def pop_responded(self, session: Session, job_id) -> Optional["Interaction"]:
        """
        If there is a responded-to interaction, delete it from the database and
        return it.
        """
        session.execute(text("BEGIN IMMEDIATE"))
        stmt = (
            select(Interaction)
            .where(Interaction.job_id == job_id)
            .where(Interaction.response != null())
            .limit(1)
        )
        i = session.scalar(stmt)
        if i is None:
            session.rollback()
            return

        session.delete(i)
        session.commit()
        return i

    @classmethod
    def awaiting_response(cls, session: Session) -> List[Tuple["Interaction", "Job"]]:
        """Returns each interaction that is waiting for a response, with its job."""
        return list(
            session.execute(
                select(Interaction, Job)
                .join(Job, Job.id == Interaction.job_id)
                .where(Interaction.response == null())
                .order_by(Interaction.id)
            )
        )

    def record_reminder(self, session: Session) -> None:
        """Records that a reminder went out for this interaction."""
        self.reminded_at = time.time()
        session.commit()

    def respond(self, session: Session, responded_by: str, response: str):
        session.execute(text("BEGIN IMMEDIATE"))
        session.refresh(self)
        if self.response is not None:
            session.rollback()
            raise AlreadyResponded(
                f"{self.responded_by} already responded to interaction id {self.id}"
            )
        self.responded_by = responded_by
        self.response = response
        session.commit()


class ErrorNote(Base):
    __tablename__ = "error_note"

    # The normalized message of the error, as the logstash poller reports it.
    message: Mapped[str] = mapped_column(primary_key=True)
    note: Mapped[str]
    user: Mapped[str]
    updated_at: Mapped[float] = mapped_column(default=time.time)

    @classmethod
    def all_by_message(cls, session: Session) -> Dict[str, "ErrorNote"]:
        return {note.message: note for note in session.scalars(select(ErrorNote))}

    @classmethod
    def save(cls, session: Session, message: str, note: str, user: str) -> None:
        """
        Add the note of a message, or replace the note that it has.

        This method starts and ends a transaction.
        """
        session.execute(text("BEGIN IMMEDIATE"))
        existing = session.get(ErrorNote, message)
        if existing:
            existing.note = note
            existing.user = user
            existing.updated_at = time.time()
        else:
            session.add(ErrorNote(message=message, note=note, user=user))
        session.commit()

    @classmethod
    def remove(cls, session: Session, message: str) -> None:
        """
        Delete the note of a message, if it has one.

        This method starts and ends a transaction.
        """
        session.execute(text("BEGIN IMMEDIATE"))
        session.execute(delete(ErrorNote).where(ErrorNote.message == message))
        session.commit()


# Keep in sync with web/src/types/TrainGroup.ts.
class TrainGroup(BasePydantic):
    name: str
    versions: List[str]
    wikis: List[str]
    selected_wikis: List[str] = Field(
        default_factory=lambda data: data["wikis"],
    )
    has_rolled: bool = False


# Keep in sync with web/src/types/TrainStatus.ts.
class TrainStatus(BasePydantic):
    groups: List[TrainGroup]
    version: str
    old_version: Optional[str]
    at_group: Optional[str]
    wiki_versions: Dict[str, str]
    wiki_count: int = 0
    task: Optional[str]
    task_url: Optional[str]
    task_status: Optional[str]
    task_release_date: Optional[str]
    task_version: Optional[str]
    warnings: List[str]

    @classmethod
    def from_info(cls, info: train.TrainInfo):
        rolled_group_i = -1
        if info.train_is_at is not None:
            try:
                rolled_group_i = train.GROUPS.index(info.train_is_at)
            except ValueError:
                pass

        return cls(
            groups=[
                TrainGroup(
                    name=name,
                    versions=[version for version in info.groups[name]],
                    wikis=[wiki for wiki in info.group_wikis[name]],
                    has_rolled=rolled_group_i >= i,
                )
                for i, name in enumerate(train.GROUPS)
            ],
            version=info.train_version,
            old_version=info.old_version,
            at_group=info.train_is_at,
            wiki_versions=info.wiki_versions,
            wiki_count=len(info.wiki_versions),
            task=info.task,
            task_url=info.task_url,
            task_status=info.task_status,
            task_release_date=info.task_release_date,
            task_version=info.task_version,
            warnings=info.warnings,
        )


class TrainPromotion(BasePydantic):
    group: str
    version: str
    old_version: str
    excluded_wikis: List[str] = Field(default_factory=list)
    original_train_status: TrainStatus

    @field_validator("group")
    @classmethod
    def _validate_group(cls, value: str) -> str:
        valid_groups = train.GROUPS + ["all"]
        if value not in valid_groups:
            raise ValueError(
                f"Invalid train group '{value}'. Must be one of: {', '.join(valid_groups)}"
            )
        return value

    @field_validator("version", "old_version")
    @classmethod
    def _validate_version(cls, value: str) -> str:
        if not BRANCH_RE.match(value):
            raise ValueError(
                "Version must match train branch format, e.g. 1.42.0-wmf.20"
            )
        return value

    @field_validator("excluded_wikis")
    @classmethod
    def _validate_excluded_wikis(cls, value: List[str]) -> List[str]:
        invalid = [wiki for wiki in value if not re.match(r"^[A-Za-z0-9_-]+$", wiki)]
        if invalid:
            raise ValueError(
                "Invalid wiki names in excluded_wikis: "
                + ", ".join(invalid)
                + ". Allowed characters are letters, digits, underscore, and hyphen."
            )
        return value

    def add_job(self, **kwargs) -> int:
        return Job.add(
            JobType.TRAIN,
            command=self.command,
            data=self.data,
            **kwargs,
        )

    @property
    def command(self):
        cmd = [
            "scap",
            "deploy-promote",
            "--yes",
            "--train",
            "--old-version",
            self.old_version,
        ]

        if self.excluded_wikis:
            cmd += ["--exclude-wikis", ",".join(self.excluded_wikis)]

        return cmd + ["--", self.group, self.version]

    @property
    def data(self):
        return self.dict(by_alias=True)


SERVICE_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9._/-]*$")
RELEASE_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9._-]*/[A-Za-z0-9][A-Za-z0-9._-]*$")


class ServiceDeployment(BasePydantic):
    service: str
    message: str
    confirm_diffs: bool = False
    # "namespace/release", or None for every release.
    release: Optional[str] = None

    @field_validator("service")
    @classmethod
    def _validate_service(cls, value: str) -> str:
        if not SERVICE_RE.match(value):
            raise ValueError(
                f"Invalid service name '{value}'. Allowed characters are letters, "
                "digits, period, underscore, slash and hyphen, and the name must "
                "start with a letter or a digit."
            )
        return value

    @field_validator("message")
    @classmethod
    def _validate_message(cls, value: str) -> str:
        value = value.strip()
        if not value:
            raise ValueError("A log message stating the deployment reason is required.")
        return value

    @field_validator("release")
    @classmethod
    def _validate_release(cls, value: Optional[str]) -> Optional[str]:
        if value is not None and not RELEASE_RE.match(value):
            raise ValueError(
                f"Invalid release '{value}'. Use the form namespace/release, "
                "for example shellbox-media/main."
            )
        return value

    def add_job(self, **kwargs) -> int:
        return Job.add(
            JobType.DEPLOY_SERVICE,
            command=self.command,
            data=self.data,
            **kwargs,
        )

    @property
    def command(self) -> List[str]:
        cmd = ["scap", "deploy-service"]

        if self.confirm_diffs:
            cmd.append("--confirm-diffs")

        if self.release:
            cmd += ["--release", self.release]

        # Everything after `--` is positional, so a message that starts with a
        # hyphen does not look like a flag.
        return cmd + ["--", self.service, self.message]

    @property
    def data(self) -> dict:
        return self.model_dump(by_alias=True)


class ErrorNoteUpdate(BasePydantic):
    message: str
    note: str

    @field_validator("message")
    @classmethod
    def _validate_message(cls, value: str) -> str:
        if not value:
            raise ValueError("The message that the note describes is required.")
        return value

    @field_validator("note")
    @classmethod
    def _validate_note(cls, value: str) -> str:
        return value.strip()


def setup_db(engine, db_filename):
    Base.metadata.create_all(engine)

    # Ensure that the database is group writable
    if os.geteuid() == os.stat(db_filename).st_uid:
        os.chmod(db_filename, 0o660)

    migrate_db(engine)


def _ensure_interaction_autoincrement_sqlite(conn):
    table_sql = conn.scalar(
        text("SELECT sql FROM sqlite_master WHERE type='table' AND name='interaction'")
    )
    if not table_sql or "AUTOINCREMENT" in table_sql.upper():
        return

    conn.execute(text("ALTER TABLE interaction RENAME TO interaction_old"))
    Interaction.__table__.create(conn)

    quoted_columns = [
        conn.dialect.identifier_preparer.quote(column.name)
        for column in Interaction.__table__.columns
    ]
    column_csv = ", ".join(quoted_columns)
    conn.execute(
        text(
            f"INSERT INTO interaction ({column_csv}) "
            f"SELECT {column_csv} FROM interaction_old"
        )
    )
    conn.execute(text("DROP TABLE interaction_old"))


def migrate_db(engine):
    logger = logging.getLogger()
    logger.info("Running db migration (if needed)")

    # xref https://alembic.sqlalchemy.org/en/latest/cookbook.html#run-alembic-operation-objects-directly-as-in-from-autogenerate
    with engine.connect() as conn:
        mc = MigrationContext.configure(conn)

        migrations = produce_migrations(mc, Base.metadata)

        operations = Operations(mc)

        use_batch = engine.name == "sqlite"

        stack = [migrations.upgrade_ops]
        while stack:
            elem = stack.pop(0)

            if use_batch and isinstance(elem, ModifyTableOps):
                with operations.batch_alter_table(
                    elem.table_name, schema=elem.schema
                ) as batch_ops:
                    for table_elem in elem.ops:
                        batch_ops.invoke(table_elem)

            elif hasattr(elem, "ops"):
                stack.extend(elem.ops)
            else:
                operations.invoke(elem)

        if use_batch:
            _ensure_interaction_autoincrement_sqlite(conn)
        conn.commit()

    logger.info("db migration finished")
