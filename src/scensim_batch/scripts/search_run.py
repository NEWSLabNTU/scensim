"""Retired (092 K2.5, 2026-12-08): K11c's interim runner is now `scensim search run <dir> --on
batch` (scensim_batch.search_exec). It refuses, naming the command."""
import sys

if __name__ == "__main__":
    sys.stderr.write("search_run.py is retired: run a search's stage with `scensim search run "
                     "<dir> --on batch --world <map export>` (scensim_batch.search_exec)\n")
    sys.exit(3)
