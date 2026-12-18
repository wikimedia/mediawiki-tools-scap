import json
import logging
import time

from sqlalchemy.orm import Session

import scap.spiderpig
from scap.spiderpig.model import Interaction, Job

# How often the loop looks for an interaction that needs a reminder.
POLL_INTERVAL = 30

# How long an interaction waits for a response before the first reminder.
FIRST_INTERVAL = 5 * 60

# The longest gap between two reminders.
MAX_INTERVAL = 60 * 60


def _is_due(interaction: Interaction, now: float) -> bool:
    if interaction.created_at is None:
        return False
    last = interaction.reminded_at or interaction.created_at
    gap = min(last - interaction.created_at + FIRST_INTERVAL, MAX_INTERVAL)
    return now - last >= gap


def _human_wait(seconds: float) -> str:
    """Returns the wait so far, as a reminder states it: "35m", "1h 15m", "25h 15m"."""
    minutes = int(seconds // 60)
    if minutes < 60:
        return f"{minutes}m"
    hours, minutes = divmod(minutes, 60)
    return f"{hours}h {minutes:02d}m"


def _reminder(interaction: Interaction, job: Job, spiderpig_url: str) -> str:
    """The text of one reminder, addressed to the user who started the job."""
    command = " ".join(json.loads(job.command))
    waited = _human_wait(time.time() - interaction.created_at)
    return (
        f"{job.user}: {spiderpig_url.rstrip('/')}/jobs/{job.id} ({command}) "
        f"has waited {waited} for a response: {interaction.prompt.splitlines()[0]}"
    )


def send_due_reminders(
    session: Session, notifier: logging.Logger, spiderpig_url: str
) -> int:
    """Sends a reminder for each interaction that is due one.

    Returns how many reminders went out (for tests).
    """
    now = time.time()
    due = [
        (interaction, job)
        for interaction, job in Interaction.awaiting_response(session)
        if _is_due(interaction, now)
    ]
    for interaction, job in due:
        notifier.info(_reminder(interaction, job, spiderpig_url))
        interaction.record_reminder(session)
    return len(due)


def mainloop(cfg, logger, db_filename):
    """
    Periodically announce each interaction that is waiting for a response.
    """
    engine = scap.spiderpig.engine(db_filename)
    notifier = logging.getLogger("scap.notify")

    while True:
        try:
            with Session(engine) as session:
                send_due_reminders(session, notifier, cfg["spiderpig_url"])
        except Exception as e:
            logger.error(f"Reminder error: {e}")

        time.sleep(POLL_INTERVAL)
