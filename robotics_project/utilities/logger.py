"""Structured logging and time-series data capture.

Purpose
-------
Two responsibilities:

1. A thin wrapper around the stdlib :mod:`logging` module giving every component a
   consistently-formatted logger (``get_logger(__name__)``).
2. A :class:`DataLogger` that accumulates per-step time-series records (joint
   positions/velocities/accelerations, tracking/pose/pixel errors, energy, timing)
   and flushes them to CSV + a JSON summary for later plotting and metrics.

Inputs / Outputs
----------------
- ``DataLogger.log_step(**fields)`` appends a record (a flat dict of scalars).
- ``DataLogger.save()`` writes ``logs/run_log.csv`` and ``logs/run_summary.json``.

Complexity
----------
O(1) amortised per record; O(N) at save time for N records.
"""

from __future__ import annotations

import csv
import json
import logging
import os
from typing import Any, Dict, List, Optional

from config import CONFIG, LoggingConfig


_CONFIGURED = False


def _configure_root(level: str) -> None:
    global _CONFIGURED
    if _CONFIGURED:
        return
    logging.basicConfig(
        level=getattr(logging, level.upper(), logging.INFO),
        format="%(asctime)s | %(levelname)-7s | %(name)-22s | %(message)s",
        datefmt="%H:%M:%S",
    )
    _CONFIGURED = True


def get_logger(name: str, level: Optional[str] = None) -> logging.Logger:
    """Return a configured logger for ``name`` (typically ``__name__``)."""
    _configure_root(level or CONFIG.logging.level)
    return logging.getLogger(name)


class DataLogger:
    """Collect flat scalar records over a run and persist them to CSV + JSON.

    Records need not all share the same keys; the CSV header is the union of all
    keys seen, and missing values are written as empty cells.
    """

    def __init__(self, cfg: Optional[LoggingConfig] = None) -> None:
        self.cfg = cfg or CONFIG.logging
        self._records: List[Dict[str, Any]] = []
        self._log = get_logger("DataLogger")
        os.makedirs(self.cfg.log_dir, exist_ok=True)

    def log_step(self, **fields: Any) -> None:
        """Append a single time-step record (all values should be scalars)."""
        self._records.append(dict(fields))
        if len(self._records) % self.cfg.flush_every == 0:
            self._log.debug("Buffered %d records", len(self._records))

    @property
    def records(self) -> List[Dict[str, Any]]:
        return self._records

    def _fieldnames(self) -> List[str]:
        keys: List[str] = []
        seen = set()
        for rec in self._records:
            for k in rec:
                if k not in seen:
                    seen.add(k)
                    keys.append(k)
        return keys

    def save_csv(self, path: Optional[str] = None) -> str:
        """Write all records to CSV; returns the path written."""
        path = path or os.path.join(self.cfg.log_dir, self.cfg.csv_filename)
        fieldnames = self._fieldnames()
        with open(path, "w", newline="") as fh:
            writer = csv.DictWriter(fh, fieldnames=fieldnames)
            writer.writeheader()
            for rec in self._records:
                writer.writerow(rec)
        self._log.info("Wrote %d records to %s", len(self._records), path)
        return path

    def save_summary(self, summary: Dict[str, Any], path: Optional[str] = None) -> str:
        """Write a JSON summary (metrics, config snapshot, etc.)."""
        path = path or os.path.join(self.cfg.log_dir, self.cfg.json_filename)
        with open(path, "w") as fh:
            json.dump(summary, fh, indent=2, default=str)
        self._log.info("Wrote run summary to %s", path)
        return path

    def save(self, summary: Optional[Dict[str, Any]] = None) -> None:
        """Convenience: write both CSV and (optional) JSON summary."""
        self.save_csv()
        if summary is not None:
            self.save_summary(summary)
