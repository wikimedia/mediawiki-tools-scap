import json
import logging
import re
from io import StringIO
import subprocess
import sys
from textwrap import dedent
import unittest
from unittest.mock import call, Mock, patch
from time import sleep

import pytest

from scap import log


class FilterTest(unittest.TestCase):
    def setUp(self):
        self.root_logger = logging.getLogger("A")
        self.root_logger.setLevel(logging.INFO)

        for handler in self.root_logger.handlers:
            self.root_logger.removeHandler(handler)

        self.stream = StringIO()
        self.root_handler = logging.StreamHandler(self.stream)
        self.root_logger.addHandler(self.root_handler)

        self.b_logger = self.root_logger.getChild("B")
        self.c_logger = self.b_logger.getChild("C")

    def test_filter_filters_matching(self):
        logfilter = log.Filter({"name": "A.B.*"})

        self.root_handler.addFilter(logfilter)

        self.b_logger.info("please log this")
        self.c_logger.info("do not log this")

        assert self.stream.getvalue() == "please log this\n"

    def test_filter_filters_matching_regex(self):
        logfilter = log.Filter({"name": re.compile(r"^A\.B\.")})

        self.root_handler.addFilter(logfilter)

        self.b_logger.info("please log this")
        self.c_logger.info("do not log this")

        assert self.stream.getvalue() == "please log this\n"

    def test_filter_filters_matching_lambda(self):
        logfilter = log.Filter({"levelno": lambda lvl: lvl < logging.WARNING})

        self.root_handler.addFilter(logfilter)

        self.b_logger.warning("please log this")
        self.c_logger.info("do not log this")

        assert self.stream.getvalue() == "please log this\n"

    def test_filter_can_invert_behavior(self):
        logfilter = log.Filter({"name": "A.B.*"}, invert=False)

        self.root_handler.addFilter(logfilter)

        self.b_logger.info("please log this")
        self.c_logger.info("do not log this")

        assert self.stream.getvalue() == "do not log this\n"

    def test_helpful_typeerror(self):
        """
        Ensure TypeError message is helpful.

        This test ensures that even if the LogstashFormatter fails to format a
        message, we still see the information it was trying to format.
        """
        args = ["10"]
        msg = r"I think this \%s is escaped! Favorite Number: %d"
        record = logging.makeLogRecord({"msg": msg, "args": args})
        formatter = log.LogstashFormatter()
        with self.assertRaises(TypeError) as e:
            formatter.format(record)

        self.assertIn(args[0], str(e.exception))
        self.assertIn(msg, str(e.exception))


def test_filter_loads():
    expression = r"""
        foo == 'bar.*' baz ~ "qux"
        blah = splat.*
    """

    logfilter = log.Filter.loads(expression)

    assert isinstance(logfilter, log.Filter)


def test_filter_loads_filters_correctly():
    expression = r"""
        name == foo.*.baz
        msg ~ 'log'
    """

    logfilter = log.Filter.loads(expression, invert=False)

    record = ["foo.bar.baz", logging.DEBUG, "", 0, "bologna", [], None]
    record = logging.LogRecord(*record)
    assert logfilter.filter(record)

    record = ["bar.baz", logging.DEBUG, "", 0, "bologna", [], None]
    record = logging.LogRecord(*record)
    assert not logfilter.filter(record)


def test_filter_loads_supports_numeric_comparisons():
    expression = r"""
        levelno > 10
    """

    logfilter = log.Filter.loads(expression, invert=False)

    record = ["", 10, "", 0, "bologna", [], None]
    record = logging.LogRecord(*record)
    assert not logfilter.filter(record)

    record = ["", 20, "", 0, "", [], None]
    record = logging.LogRecord(*record)
    assert logfilter.filter(record)


def test_filter_parse():
    expression = r"""
        foo == 'bar.*' baz ~ "qux"
        blah = splat.*
    """

    elements = list(log.Filter.parse(expression))

    assert elements == [
        ("foo", "==", "bar.*"),
        ("baz", "~", "qux"),
        ("blah", "=", "splat.*"),
    ]


@pytest.mark.parametrize(
    "console_level,name,msg,shown",
    [
        (logging.INFO, "urllib3.connectionpool", "Retrying (%r) after ...", False),
        (logging.INFO, "urllib3.connectionpool", "Connection pool is full", True),
        (logging.DEBUG, "urllib3.connectionpool", "Retrying (%r) after ...", True),
    ],
)
def test_setup_loggers_console_hides_urllib3_retries(console_level, name, msg, shown):
    console = logging.StreamHandler(StringIO())
    cfg = {
        "log_json": False,
        "udp2log_host": None,
        "use_syslog": False,
        "tcpircbot_host": None,
    }
    record = logging.LogRecord(name, logging.WARNING, __file__, 1, msg, None, None)

    scap_sh = logging.getLogger("scap.sh")
    with (
        patch.object(logging.root, "handlers", [console]),
        patch.object(logging.root, "level", logging.root.level),
        patch.object(scap_sh, "level", scap_sh.level),
    ):
        log.setup_loggers(cfg, console_level=console_level)

    assert bool(console.filter(record)) == shown


@pytest.mark.parametrize("console_level", [logging.INFO, logging.DEBUG])
@pytest.mark.parametrize(
    "name,shown", [("scap.alert", False), ("deploy-promote", True)]
)
def test_setup_loggers_console_hides_alerts(console_level, name, shown):
    console = logging.StreamHandler(StringIO())
    cfg = {
        "log_json": False,
        "udp2log_host": None,
        "use_syslog": False,
        "tcpircbot_host": None,
    }
    record = logging.LogRecord(
        name, logging.WARNING, __file__, 1, "The revert failed.", None, None
    )

    scap_sh = logging.getLogger("scap.sh")
    with (
        patch.object(logging.root, "handlers", [console]),
        patch.object(logging.root, "level", logging.root.level),
        patch.object(scap_sh, "level", scap_sh.level),
    ):
        log.setup_loggers(cfg, console_level=console_level)

    assert bool(console.filter(record)) == shown


def test_make_record():
    data = dedent(
        """
        {
            "name": "foo",
            "filename": "foo_file",
            "levelno": 10,
            "lineno": 123,
            "msg": "foo message",
            "exc_text": "foo exception",
            "foo_extra": "bar",
            "funcName": null,
            "created": 1444873813.116016,
            "msecs": 116.01591110229492,
            "relativeCreated": 38272.172927856445
        }
    """
    )

    record = log.JSONFormatter.make_record(data)

    assert isinstance(record, logging.LogRecord)

    assert record.name == "foo"
    assert record.args == ()
    assert record.filename == "foo_file"
    assert record.levelno == 10
    assert record.lineno == 123
    assert record.msg == "foo message"
    assert record.exc_text == "foo exception"
    assert record.foo_extra == "bar"
    assert record.created == 1444873813.116016
    assert record.msecs == 116.01591110229492
    assert record.relativeCreated == 38272.172927856445


def test_format_includes_all_serializable_logrecord_fields():
    formatter = log.JSONFormatter()

    args = ["foo", logging.DEBUG, "foo_file", 123, "foo message", [], None]
    record = logging.LogRecord(*args)
    record.exc_text = "foo exception text"
    line = formatter.format(record)

    # we can't reliably test an unordered JSON string so load it back in
    parsed = json.loads(line)

    assert isinstance(parsed, dict)
    assert "name" in parsed
    assert "levelno" in parsed
    assert "filename" in parsed
    assert "lineno" in parsed
    assert "msg" in parsed
    assert "funcName" in parsed
    assert "created" in parsed
    assert "msecs" in parsed
    assert "relativeCreated" in parsed
    assert "exc_text" in parsed

    assert parsed["name"] == "foo"
    assert parsed["levelno"] == logging.DEBUG
    assert parsed["filename"] == "foo_file"
    assert parsed["lineno"] == 123
    assert parsed["msg"] == "foo message"
    assert parsed["funcName"] is None
    assert parsed["created"] == record.created
    assert parsed["msecs"] == record.msecs
    assert parsed["relativeCreated"] == record.relativeCreated
    assert parsed["exc_text"] == record.exc_text


def test_format_includes_extra_fields():
    formatter = log.JSONFormatter()

    args = ["foo", logging.DEBUG, "foo_file", 123, "foo message", [], None]
    record = logging.LogRecord(*args)
    record.__dict__["foo_extra"] = "bar"
    line = formatter.format(record)

    # we can't reliably test an unordered JSON string so load it back in
    parsed = json.loads(line)

    assert isinstance(parsed, dict)
    assert "foo_extra" in parsed
    assert parsed["foo_extra"] == "bar"


def test_format_includes_exceptions_as_text():
    formatter = log.JSONFormatter()

    args = ["foo", logging.DEBUG, "foo_file", 123, "foo message", [], None]
    record = logging.LogRecord(*args)

    try:
        raise RuntimeError("fail fail fail")
    except RuntimeError:
        record.exc_info = sys.exc_info()

    line = formatter.format(record)

    # we can't reliably test an unordered JSON string so load it back in
    parsed = json.loads(line)

    assert isinstance(parsed, dict)
    assert "exc_info" not in parsed
    assert "exc_text" in parsed
    assert "RuntimeError: fail fail fail" in parsed["exc_text"]


def test_progress():
    reporter = log.ProgressReporter(name="TestProgress", expect=100)
    reporter.start()
    for _ in range(0, 100):
        reporter.add_success()
    reporter.finish()

    assert reporter.percent_complete == 100
    assert (reporter.ok + reporter.failed) == reporter.done


def test_progress_does_not_repeat_the_last_line():
    """The report of the end says nothing when the report before it said it."""
    output = StringIO()

    with patch("sys.stdout.isatty", return_value=False):
        reporter = log.ProgressReporter(name="TestProgress", expect=2, fd=output)
        reporter.start()
        reporter.set_success(2)
        # The deployment ends with the numbers that the report above holds.
        reporter.finish()

    lines = [line for line in output.getvalue().splitlines() if line.strip()]
    assert len(lines) == 2, lines
    assert "0%" in lines[0]
    assert "100%" in lines[1]


def test_ecs_event_fields_to_logstash(caplog):
    caplog.set_level(logging.INFO)
    fname = "test_ecs_event_fields_to_logstash"

    t = log.Timer(description="Testing ECS event fields are in log records", name=fname)
    with t:
        # ECS start and end assume milisecond resolution
        sleep(0.001)
        pass

    formatter = log.LogstashFormatter()
    (start, finish) = map(json.loads, map(formatter.format, caplog.records))

    assert start["event.action"] == fname
    assert finish["event.action"] == fname

    assert "event.end" in finish

    assert isinstance(start["event.start"], int)
    assert start["event.start"] == finish["event.start"]

    assert isinstance(finish["event.end"], int)
    assert isinstance(finish["event.duration"], int)

    assert finish["event.end"] > finish["event.start"]


def test_timer_no_name():
    # Verify that these operations complete without exceptions
    with log.Timer("x", name=None):
        sleep(0.001)


def test_timer_records_duration():
    metrics = Mock()
    with log.Timer("Sync k8s", name="sync-prod-k8s", metrics=metrics):
        pass

    metrics.operation_duration.observe.assert_called_once()
    assert metrics.operation_duration.observe.call_args.kwargs == {
        "operation": "sync_prod_k8s"
    }


@patch.dict("os.environ", clear=True)
def test_AnsiColorFormatter_colorize():
    fmt = log.AnsiColorFormatter(colorize=True)
    assert fmt.colorize is True


@patch.dict("os.environ", clear=True)
def test_AnsiColorFormatter_colorize_tty():
    with patch("sys.stderr.isatty", return_value=True):
        fmt = log.AnsiColorFormatter()
        assert fmt.colorize is True


@patch.dict("os.environ", clear=True)
def test_AnsiColorFormatter_no_color_on_non_tty():
    with patch("sys.stderr.isatty", return_value=False):
        fmt = log.AnsiColorFormatter()
        assert fmt.colorize is False


@patch.dict("os.environ", {"FORCE_COLOR": ""}, clear=True)
def test_AnsiColorFormatter_colorize_on_non_tty_with_FORCE_COLOR():
    with patch("sys.stderr.isatty", return_value=False):
        fmt = log.AnsiColorFormatter()
        assert fmt.colorize is True


def test_pipe():
    logger = Mock()
    logger.log = Mock()

    with log.pipe(logger=logger, level=logging.DEBUG) as out:
        subprocess.run("echo foo && echo bar", shell=True, stdout=out)

    logger.log.assert_has_calls(
        [
            call(logging.DEBUG, "foo"),
            call(logging.DEBUG, "bar"),
        ]
    )


@patch("scap.log.socket.gethostname", return_value="deploy1003")
@patch("scap.utils.get_real_username", return_value="deployer")
@patch("scap.log.socket.socket")
def test_IRCSocketHandler_replaces_line_breaks(mock_socket, *_):
    handler = log.IRCSocketHandler("localhost", 9200)
    record = logging.LogRecord(
        "scap.announce",
        logging.INFO,
        __file__,
        0,
        "Could not read the state of:\n /srv/a in eqiad: X\r\n /srv/b in codfw: Y",
        (),
        None,
    )

    handler.emit(record)

    mock_socket.return_value.sendall.assert_called_once_with(
        b"!log deployer@deploy1003 Could not read the state of:"
        b" /srv/a in eqiad: X /srv/b in codfw: Y"
    )


@patch("scap.log.socket.gethostname", return_value="deploy1003")
@patch("scap.utils.get_real_username", return_value="deployer")
@patch("scap.log.socket.socket")
def test_IRCNotifySocketHandler_leaves_out_the_log_prefix(mock_socket, *_):
    handler = log.IRCNotifySocketHandler("localhost", 9200)
    record = logging.LogRecord(
        "scap.notify",
        logging.INFO,
        __file__,
        0,
        "job 48213 has waited 5m for a response",
        (),
        None,
    )

    handler.emit(record)

    mock_socket.return_value.sendall.assert_called_once_with(
        b"deployer@deploy1003 job 48213 has waited 5m for a response"
    )
