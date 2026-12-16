# -*- coding: utf-8 -*-
"""
    scap.canary_comparison
    ~~~~~~~~~~~~~~~~~~~~~~
    Compares the traffic and the errors of the canary release of each
    namespace with those of its other releases, for the debug log (T435419)
"""
from typing import Dict, Optional, Set, Tuple

import requests

from scap import logstash, thanos
from scap.logstash_checker import ERROR_REQUESTS_AGG, error_records_query


class CanaryComparison:
    def __init__(
        self,
        canary_releases: Dict[str, Set[str]],
        thanos_url: Optional[str],
        logstash_url: str,
        logstash_credentials_file: Optional[str],
        logger,
    ):
        """
        `canary_releases` maps each deployed namespace to the names of its
        canary releases, e.g. {"mw-web": {"canary"}, "mw-debug": set()}.
        """
        self.canary_releases = canary_releases
        self.thanos_url = thanos_url
        self.logstash = logstash.Logstash(logstash_url, None, logstash_credentials_file)
        self.logger = logger

    def log(self, start: float, end: float):
        """Logs the comparison of each namespace between the Unix times `start` and `end`."""
        span = round(end - start)
        self.logger.debug(
            f"Comparing canary and non-canary traffic over the {span} seconds "
            "since the canaries were updated"
        )

        namespaces = sorted(
            ns for ns, releases in self.canary_releases.items() if releases
        )
        without_canary = sorted(
            ns for ns, releases in self.canary_releases.items() if not releases
        )
        if without_canary:
            self.logger.debug(
                f"No canary release to compare in {', '.join(without_canary)}"
            )
        if not namespaces:
            return

        request_rates, rates_problem = self._request_rates(namespaces, end, span)
        error_requests, errors_problem = self._error_requests(namespaces, start, end)

        for namespace in namespaces:
            # Logged with the message, for later analysis. A value that is not
            # available is None.
            data = {
                "namespace": namespace,
                "canary_releases": sorted(self.canary_releases[namespace]),
                "start": int(start * 1000),
                "end": int(end * 1000),
                "canary_requests_per_second": None,
                "non_canary_requests_per_second": None,
                "canary_error_requests": None,
                "non_canary_error_requests": None,
            }
            if request_rates is None:
                rates = f"requests/s not available ({rates_problem})"
            else:
                canary, other = request_rates.get(namespace, (None, None))
                data["canary_requests_per_second"] = canary
                data["non_canary_requests_per_second"] = other
                rates = (
                    f"requests/s canary {_rate(canary)}, non-canary {_rate(other)} "
                    f"({_ratio(canary, other)})"
                )
            if error_requests is None:
                errors = f"requests with errors not available ({errors_problem})"
            else:
                canary, other = error_requests.get(namespace, (0, 0))
                canary, other = canary or 0, other or 0
                data["canary_error_requests"] = canary
                data["non_canary_error_requests"] = other
                errors = (
                    f"requests with errors canary {canary}, non-canary {other} "
                    f"({_ratio(canary, other)})"
                )
            self.logger.debug(
                f"{namespace}: {rates}; {errors}", extra={"canary_comparison": data}
            )

    def _split(self, namespace: str, release: str, value, totals: dict):
        """
        Adds `value` to the canary or the non-canary total of `namespace`. A
        total that nothing was added to is None.
        """
        canary, other = totals.get(namespace, (None, None))
        if release in self.canary_releases.get(namespace, ()):
            canary = (canary or 0) + value
        else:
            other = (other or 0) + value
        totals[namespace] = (canary, other)

    def _request_rates(
        self, namespaces: list, end: float, span: int
    ) -> Tuple[Optional[dict], Optional[str]]:
        """
        Returns the requests per second of each namespace as (canary,
        non-canary), or None and the reason there are none.
        """
        # Prometheus scrapes the envoy metrics every 30 seconds. A range of at
        # least four scrape intervals allows for samples that are not yet
        # ingested and for a failed scrape:
        # https://grafana.com/docs/grafana/latest/datasources/prometheus/template-variables/#use-__rate_interval
        # https://www.robustperception.io/what-range-should-i-use-with-rate/
        min_span = 4 * 30

        if not self.thanos_url:
            return None, "thanos_query_url is not set"
        if span < min_span:
            return None, f"{span} seconds is shorter than {min_span}"

        promql = (
            "sum by (kubernetes_namespace, release) (increase("
            'envoy_http_downstream_rq_total{envoy_http_conn_manager_prefix=~"ingress_https_.*", '
            f'kubernetes_namespace=~"{"|".join(namespaces)}"}}[{span}s]))'
        )
        try:
            result = thanos.query(self.thanos_url, promql, time=end, dedup=True)
            totals = {}
            for series in result:
                self._split(
                    series["metric"]["kubernetes_namespace"],
                    series["metric"]["release"],
                    float(series["value"][1]) / span,
                    totals,
                )
        except (requests.RequestException, ValueError, KeyError) as e:
            return None, f"could not query Thanos: {e}"
        return totals, None

    def _error_requests(
        self, namespaces: list, start: float, end: float
    ) -> Tuple[Optional[dict], Optional[str]]:
        """
        Returns the requests with errors of each namespace as (canary,
        non-canary), or None and the reason there are none.
        """
        namespace_field = "kubernetes.labels.deployment.keyword"
        q = {
            "size": 0,
            "query": error_records_query(
                [
                    {"terms": {namespace_field: namespaces}},
                    {
                        "range": {
                            "@timestamp": {
                                "gte": int(start * 1000),
                                "lte": int(end * 1000),
                                "format": "epoch_millis",
                            }
                        }
                    },
                ]
            ),
            "aggs": {
                "namespaces": {
                    "terms": {"field": namespace_field, "size": len(namespaces)},
                    "aggs": {
                        "releases": {
                            "terms": {
                                "field": "kubernetes.labels.release.keyword",
                                "size": 100,
                            },
                            "aggs": {"error_requests": ERROR_REQUESTS_AGG},
                        }
                    },
                }
            },
        }
        try:
            r = self.logstash.run_query(q)
            totals = {}
            for namespace in r["aggregations"]["namespaces"]["buckets"]:
                for release in namespace["releases"]["buckets"]:
                    self._split(
                        namespace["key"],
                        release["key"],
                        release["error_requests"]["value"],
                        totals,
                    )
        except (logstash.CheckServiceError, ValueError, KeyError) as e:
            return None, f"could not query logstash: {e}"
        return totals, None


def _rate(value: Optional[float]) -> str:
    """
    >>> _rate(9.84)
    '9.8'
    >>> _rate(None)
    'no data'
    """
    if value is None:
        return "no data"
    return f"{value:.1f}"


def _ratio(canary, other) -> str:
    """
    >>> _ratio(138.9, 10891.7)
    'canary/non-canary 1.28%'
    >>> _ratio(2, 0)
    'canary/non-canary n/a'
    >>> _ratio(None, 600.0)
    'canary/non-canary n/a'
    """
    if canary is None or not other:
        return "canary/non-canary n/a"
    return f"canary/non-canary {canary / other * 100:.2f}%"
