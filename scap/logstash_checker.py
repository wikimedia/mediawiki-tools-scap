import collections
import math
import statistics
from typing import Optional

from scap import cli, kubernetes, logstash, logstash_checker, targets

# Re-export CheckServiceError from the logstash module so that users
# of LogstashChecker can catch logstash_checker.CheckServiceError without
# needing to import scap.logstash too.
CheckServiceError = logstash.CheckServiceError

# Counts the distinct requests among the matching records. A record without a
# reqId is not counted.
ERROR_REQUESTS_AGG = {"cardinality": {"field": "reqId.keyword"}}


@cli.command(
    "analyze-logstash",
    help="Analyze mediawiki logstash history for a deployment stage and suggest a threshold "
    "for the count of requests with errors",
)
class LogstashCheckerCommand(cli.Application):
    @cli.argument(
        "stage",
        choices=[kubernetes.CANARIES, kubernetes.PRODUCTION],
        help="Deployment stage to analyze",
    )
    @cli.argument(
        "--try",
        dest="toohigh",
        metavar="INT",
        help="Test historical samples for the selected stage using the supplied threshold value",
        type=int,
    )
    @cli.argument(
        "--scope",
        help="Analyze only the Kubernetes targets of this scope (e.g. 'pretrain'), "
        "which are the ones a logstash_check of that scope supervises. Without it, "
        "the analysis covers the targets of every scope at this stage, and the "
        "bare-metal hosts too.",
    )
    @cli.argument(
        "--window",
        type=int,
        default=kubernetes.LOGSTASH_CHECK_DEFAULT_WINDOW,
        metavar="SECONDS",
        help="Count errors in windows of this many seconds, as a logstash_check "
        "with this window does (default: %(default)s)",
    )
    @cli.argument(
        "--wiki",
        help="Count only errors reported for this wiki (e.g. 'testwiki')",
    )
    def main(self, *extra_args):
        logger = self.get_logger()
        if not self.config["logstash_url"]:
            logger.warning("logstash_url is not configured; nothing to check.")
            return

        stage = self.arguments.stage
        scope = self.arguments.scope
        wiki = self.arguments.wiki

        if scope and not self.config["deploy_mw_container_image"]:
            raise SystemExit(
                "--scope selects Kubernetes deployment targets, but "
                "deploy_mw_container_image is False"
            )

        k8s_ops = kubernetes.K8sOps(
            self, update_releases_repo=False, scope={scope} if scope else None
        )

        baremetal_hosts = []
        if scope:
            # Analyze what a logstash_check of this scope supervises: the scope's
            # Kubernetes targets at this stage, and no bare-metal hosts.
            dep_configs = k8s_ops.k8s_deployments_config.supervised_dep_configs(
                scope, stage
            )
        else:
            dep_configs = k8s_ops.get_stage_dep_configs(stage)
            if stage == kubernetes.CANARIES:
                baremetal_hosts = list(
                    set(targets.get("dsh_api_canaries", self.config).all)
                    | set(targets.get("dsh_app_canaries", self.config).all)
                )
            elif stage == kubernetes.PRODUCTION:
                baremetal_hosts = list(
                    set(targets.get("dsh_proxies", self.config).all)
                    | set(targets.get("dsh_targets", self.config).all)
                )

        targets_description = f"scope: {scope or '(all)'}, stage: {stage}"

        if not dep_configs and not baremetal_hosts:
            logger.warning(f"No deployment targets match {targets_description}.")
            return

        logger.info(
            f"Analyzing logstash history for {targets_description}, "
            f"wiki: {wiki or '(all)'}, window: {self.arguments.window}s"
        )
        logstash_checker.LogstashChecker(
            self.config["logstash_url"],
            self.arguments.window,
            dep_configs,
            baremetal_hosts,
            logger,
            self.config["logstash_credentials_file"],
            wiki,
        ).analyze(stage, self.arguments.toohigh)


def error_records_query(filters: list) -> dict:
    """
    Returns a query for the MediaWiki error records that also match `filters`.
    The logstash checks count these records.

    type and level are keyword fields. channel is a text field, so its clause
    names the .keyword subfield.
    """
    return {
        "bool": {
            "filter": filters
            + [
                {"term": {"type": "mediawiki"}},
                {"terms": {"channel.keyword": ["exception", "error"]}},
            ],
            "must_not": [{"terms": {"level": ["DEBUG"]}}],
        }
    }


def _join_counts(counts) -> str:
    """
    >>> _join_counts([3])
    '3'
    >>> _join_counts([3, 0, 2])
    '3, 0 and 2'
    """
    if len(counts) == 1:
        return str(counts[0])
    return ", ".join(str(count) for count in counts[:-1]) + f" and {counts[-1]}"


class LogstashChecker:
    def __init__(
        self,
        logstash_url,
        window_size,
        k8s_dep_configs,
        baremetal_hosts,
        logger,
        credentials_file=None,
        wiki=None,
        label=None,
    ):
        self.window_size = window_size
        self.k8s_dep_configs = k8s_dep_configs
        self.baremetal_hosts = baremetal_hosts
        self.logger = logger
        # When set, only errors reported for this wiki are counted.
        self.wiki = wiki
        # Names the checked targets in the log line, e.g. "train canaries".
        self.label = label
        self.logstash = logstash.Logstash(logstash_url, logger, credentials_file)

    def check(self, threshold, span=None) -> bool:
        """
        Returns True if fewer than `threshold` requests logged an error in each
        self.window_size-second interval of the last `span` seconds. Otherwise
        logs the top 5 errors and returns False.

        With a window of 20 and a span of 60, it counts the intervals that
        start 60, 40 and 20 seconds ago. Without a span, it counts only the
        last window.

        One request can log many errors, so the check counts requests. A single
        request once logged 103 errors in one 20-second window (T435419).
        """
        intervals = max(1, (span or 0) // self.window_size)
        r = self.logstash.run_query(self._build_query(intervals))

        assert r["hits"]["total"]["relation"] in ["eq", "gte"]
        buckets = sorted(
            r["aggregations"]["intervals"]["buckets"], key=lambda b: b["from"]
        )
        request_counts = [bucket["error_requests"]["value"] for bucket in buckets]

        targets = f" for {self.label}" if self.label else ""
        if intervals == 1:
            where = f"in the last {self.window_size} seconds"
        else:
            where = (
                f"in the {intervals} consecutive {self.window_size}-second intervals "
                f"of the last {intervals * self.window_size} seconds"
            )
        prefix = (
            f"Logstash checker counted {_join_counts(request_counts)} request(s) "
            f"with errors{targets} {where}"
        )

        if max(request_counts) >= threshold:
            self.logger.error("%s. The threshold is %d.", prefix, threshold)
            self._summarize_errors(r)
            return False
        else:
            self.logger.info("%s. OK.", prefix)
            return True

    def analyze(self, stage, toohigh=None):
        """Analyze historical error counts for a deployment stage and suggest a threshold."""
        # The Zscore used to filter outliers from the history samples
        OUTLIER_ZSCORE = 3
        # The Zscore used to suggest an error count threshold.
        THRESHOLD_ZSCORE = 3
        HISTORY_DAYS = 90

        orig_samples = samples = self._fetch_history_counts(HISTORY_DAYS)

        if not samples:
            self.logger.warning(
                "No matching logstash records found for stage %s.", stage
            )
            return

        if len(samples) < 2:
            self.logger.warning(
                "Only one window with errors was found for stage %s. "
                "That is too few to suggest a threshold.",
                stage,
            )
            return

        def summarize(samples, description):
            mean = statistics.mean(samples)
            stdev = statistics.stdev(samples)
            self.logger.info(
                "%s: #samples: %d, min: %d, mean: %.2f, stdev: %.2f, max: %d",
                description,
                len(samples),
                min(samples),
                mean,
                stdev,
                max(samples),
            )
            return mean, stdev

        if toohigh is None:
            summarize(samples, "Initial                ")
            samples, outliers = self._exclude_outliers(samples, OUTLIER_ZSCORE)
            mean, stdev = summarize(samples, "After removing outliers")

            toohigh = math.ceil(mean + THRESHOLD_ZSCORE * stdev)
            self.logger.info(
                "Suggested alert threshold for stage %s: %d (zscore=%.2f)",
                stage,
                toohigh,
                THRESHOLD_ZSCORE,
            )
        else:
            summarize(samples, "History")
            self.logger.info("Testing stage %s with threshold of %d", stage, toohigh)

        count = 0
        for sample in orig_samples:
            if sample >= toohigh:
                count += 1

        pct = count / len(orig_samples) * 100

        self.logger.info(
            "That would trigger for %d of %d samples (%.2f%%)",
            count,
            len(orig_samples),
            pct,
        )

    ###########
    # Innards #
    ###########

    def _exclude_outliers(self, data, zscore):
        mean = statistics.mean(data)
        stdev = statistics.stdev(data)
        if stdev == 0:
            return data, []
        toohigh = mean + stdev * zscore

        res = []
        outliers = []

        for x in data:
            if x >= toohigh:
                outliers.append(x)
            else:
                res.append(x)

        return res, outliers

    # A bool clause combines other clauses. The name of the list decides how:
    #   filter    every clause must match
    #   should    at least one clause must match (with minimum_should_match 1)
    #   must_not  no clause may match
    # A list of filter clauses is an AND. A bool with should is an OR.
    #
    # These clauses match a field:
    #   term      the field holds one value
    #   terms     the field holds any of several values
    #   range     the field falls between bounds
    def _deployment_filters(self) -> list:
        deployments_by_release = collections.defaultdict(set)
        for dep_config in self.k8s_dep_configs:
            deployments_by_release[dep_config.release].add(dep_config.namespace)

        release_field = "kubernetes.labels.release.keyword"
        deployment_field = "kubernetes.labels.deployment.keyword"

        return [
            {
                "bool": {
                    "filter": [
                        {"term": {release_field: release}},
                        {"terms": {deployment_field: sorted(deployments)}},
                    ]
                }
            }
            for release, deployments in sorted(deployments_by_release.items())
        ]

    def _baremetal_filter(self) -> Optional[dict]:
        if not self.baremetal_hosts:
            return None

        # Logstash stores baremetal hostnames without the domain suffix.
        hostnames = sorted({host.split(".")[0] for host in self.baremetal_hosts})
        return {"terms": {"host": hostnames}}

    def _build_base_query(self) -> dict:
        """
        Build a query filtering for the relevant deployment targets, record type,
        channel, and (when set) wiki.

        Do not use a query_string clause here. It splits "mw-pretrain" into
        "mw" and "pretrain", and then it matches a namespace that holds
        either part (T435419).

        type, host and level are keyword fields. channel, wiki and the
        kubernetes labels are text fields, so those clauses name the .keyword
        subfield.
        """
        targets = self._deployment_filters()

        baremetal = self._baremetal_filter()
        if baremetal:
            targets.append(baremetal)

        if not targets:
            filters = [{"match_none": {}}]
        else:
            filters = [{"bool": {"should": targets, "minimum_should_match": 1}}]
            if self.wiki:
                # Records without a wiki field do not match.
                filters.append({"term": {"wiki.keyword": self.wiki}})

        return {"query": error_records_query(filters)}

    def _fetch_history_counts(self, history_days) -> list:
        """
        Returns the count of requests with errors in each window of the last
        history_days days. A window with no error is left out.

        Uses a composite aggregation with pagination to avoid Elasticsearch's
        max_buckets limit, which would be exceeded when scanning large time
        ranges at small (window_size) intervals.
        """
        PAGE_SIZE = 10000
        base_q = self._build_base_query()
        base_q["size"] = 0
        base_q["query"]["bool"]["filter"].append(
            {
                "range": {
                    "@timestamp": {
                        "lte": "now",
                        "gte": f"now-{history_days}d",
                    }
                },
            },
        )

        counts = []
        after_key = None

        while True:
            sources = [
                {
                    "timestamp": {
                        "date_histogram": {
                            "field": "@timestamp",
                            "fixed_interval": f"{self.window_size}s",
                            "time_zone": "UTC",
                        }
                    }
                }
            ]
            composite = {"size": PAGE_SIZE, "sources": sources}
            if after_key is not None:
                composite["after"] = after_key

            q = dict(base_q)
            q["aggs"] = {
                "counts": {
                    "composite": composite,
                    "aggs": {"error_requests": ERROR_REQUESTS_AGG},
                }
            }

            r = self.logstash.run_query(q)
            buckets = r["aggregations"]["counts"]["buckets"]
            counts.extend(bucket["error_requests"]["value"] for bucket in buckets)

            after_key = r["aggregations"]["counts"].get("after_key")
            if after_key is None or len(buckets) < PAGE_SIZE:
                break

        return counts

    def _build_query(self, intervals=1) -> dict:
        """
        Returns a query for the last `intervals` windows, with a count of
        requests with errors in each window.
        """
        q = self._build_base_query()

        # Return up to 500 log records
        q["size"] = 500

        q["query"]["bool"]["filter"].append(
            {
                "range": {
                    "@timestamp": {
                        "lte": "now",
                        "gte": f"now-{intervals * self.window_size}s",
                    }
                },
            },
        )

        def moment(windows_ago):
            return f"now-{windows_ago * self.window_size}s" if windows_ago else "now"

        q["aggs"] = {
            "intervals": {
                "date_range": {
                    "field": "@timestamp",
                    "ranges": [
                        {"from": moment(ago), "to": moment(ago - 1)}
                        for ago in range(intervals, 0, -1)
                    ],
                },
                "aggs": {"error_requests": ERROR_REQUESTS_AGG},
            }
        }

        return q

    def _summarize_errors(self, r):
        hits = collections.Counter()
        for hit in r["hits"]["hits"]:
            message = logstash.error_message(hit["_source"])
            hits[message] += 1

        top = hits.most_common(5)

        msg = [f"Top {len(top)} errors:"]
        for message, count in top:
            msg.append(f"[{count} hits] {message}")

        self.logger.error("%s", "\n".join(msg))
