import datetime
import logging
import pathlib
import sys

import requests

from scap import thanos
from scap.canary_comparison import CanaryComparison

sys.path.insert(0, str(pathlib.Path(__file__).parents[2] / "local-dev"))

import fake_logstash  # noqa: E402

NOW = datetime.datetime(2026, 9, 4, 12, 0, 0, tzinfo=datetime.timezone.utc)
END = NOW.timestamp()

# Requests in the last 120 seconds, by namespace and release.
THANOS_RESULT = [
    {"metric": {"kubernetes_namespace": ns, "release": release}, "value": [END, count]}
    for ns, release, count in [
        ("mw-web", "canary", "600"),
        ("mw-web", "main", "30000"),
        ("mw-web", "next", "6000"),
        ("mw-api-ext", "canary", "120"),
        ("mw-api-ext", "main", "6000"),
    ]
]


def _comparison(mocker, thanos_url="https://thanos.example", thanos_result=None):
    """A comparison that asks the fake logstash, and Thanos for `thanos_result`."""
    query = mocker.patch(
        "scap.thanos.query",
        return_value=THANOS_RESULT if thanos_result is None else thanos_result,
    )
    comparison = CanaryComparison(
        {
            "mw-web": {"canary"},
            "mw-api-ext": {"canary"},
            "mw-debug": set(),
            "mw-misc": set(),
        },
        thanos_url,
        "http://fake-logstash.example",
        None,
        logging.getLogger("test.canary_comparison"),
    )
    comparison.logstash.run_query = lambda q: fake_logstash.search(q, NOW)
    return comparison, query


def test_each_namespace_is_compared(mocker, caplog):
    comparison, query = _comparison(mocker)

    with caplog.at_level(logging.DEBUG):
        comparison.log(END - 120, END)

    # The fake holds 1 request with errors for the canary release of mw-web,
    # and 3 for its main release.
    assert (
        "mw-web: requests/s canary 5.0, non-canary 300.0 (canary/non-canary 1.67%); "
        "requests with errors canary 1, non-canary 3 (canary/non-canary 33.33%)"
    ) in caplog.text
    assert "mw-api-ext: requests/s canary 1.0, non-canary 50.0" in caplog.text
    # One line names every namespace without a canary release.
    assert "No canary release to compare in mw-debug, mw-misc" in caplog.text

    promql = query.call_args.args[1]
    assert "[120s]" in promql
    assert 'kubernetes_namespace=~"mw-api-ext|mw-web"' in promql
    assert query.call_args.kwargs == {"time": END, "dedup": True}


def test_each_line_holds_its_data(mocker, caplog):
    comparison, query = _comparison(mocker)

    with caplog.at_level(logging.DEBUG):
        comparison.log(END - 120, END)

    data = [
        r.canary_comparison for r in caplog.records if hasattr(r, "canary_comparison")
    ]
    assert data == [
        {
            "namespace": "mw-api-ext",
            "canary_releases": ["canary"],
            "start": int((END - 120) * 1000),
            "end": int(END * 1000),
            "canary_requests_per_second": 1.0,
            "non_canary_requests_per_second": 50.0,
            "canary_error_requests": mocker.ANY,
            "non_canary_error_requests": mocker.ANY,
        },
        {
            "namespace": "mw-web",
            "canary_releases": ["canary"],
            "start": int((END - 120) * 1000),
            "end": int(END * 1000),
            "canary_requests_per_second": 5.0,
            "non_canary_requests_per_second": 300.0,
            "canary_error_requests": 1,
            "non_canary_error_requests": 3,
        },
    ]


def test_a_short_span_has_no_request_rates(mocker, caplog):
    comparison, query = _comparison(mocker)

    with caplog.at_level(logging.DEBUG):
        comparison.log(END - 20, END)

    assert (
        "mw-web: requests/s not available (20 seconds is shorter than 120); "
        "requests with errors canary 1, non-canary 3"
    ) in caplog.text
    query.assert_not_called()


def test_without_a_thanos_url(mocker, caplog):
    comparison, query = _comparison(mocker, thanos_url=None)

    with caplog.at_level(logging.DEBUG):
        comparison.log(END - 120, END)

    assert "requests/s not available (thanos_query_url is not set)" in caplog.text
    query.assert_not_called()


def test_a_thanos_failure_is_logged(mocker, caplog):
    comparison, query = _comparison(mocker)
    query.side_effect = requests.ConnectionError("Connection refused")

    with caplog.at_level(logging.DEBUG):
        comparison.log(END - 120, END)

    assert (
        "mw-web: requests/s not available (could not query Thanos: Connection refused); "
        "requests with errors canary 1, non-canary 3"
    ) in caplog.text
    mw_web = caplog.records[-1].canary_comparison
    assert mw_web["canary_requests_per_second"] is None
    assert mw_web["canary_error_requests"] == 1


def test_a_release_without_samples_has_no_data(mocker, caplog):
    # A new canary pod may not have been scraped twice yet.
    comparison, query = _comparison(
        mocker,
        thanos_result=[r for r in THANOS_RESULT if r["metric"]["release"] != "canary"],
    )

    with caplog.at_level(logging.DEBUG):
        comparison.log(END - 120, END)

    assert (
        "mw-web: requests/s canary no data, non-canary 300.0 (canary/non-canary n/a); "
        "requests with errors canary 1, non-canary 3"
    ) in caplog.text


def test_thanos_query_sends_time_and_dedup(mocker):
    response = requests.Response()
    response.status_code = 200
    response._content = b'{"status": "success", "data": {"result": []}}'
    get = mocker.patch("requests.get", return_value=response)

    thanos.query("https://thanos.example", "up", time=END, dedup=True)

    assert get.call_args.kwargs["params"] == {
        "query": "up",
        "time": END,
        "dedup": "true",
    }
