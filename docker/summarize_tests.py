"""Summarise the gtest/rostest JUnit XML files written by catkin run_tests.

Only the counters of the top-level <testsuite(s)> element are read (regex, no XML parser needed).
"""
import glob
import io
import os
import re
import sys

HEADER = re.compile(r"<testsuites?\b([^>]*)>")


def counter(attrs, name):
    match = re.search(r'\b%s="(\d+)"' % name, attrs)
    return int(match.group(1)) if match else 0


def main(result_dir):
    total = failures = errors = 0
    bad = []
    files = sorted(glob.glob(os.path.join(result_dir, "*.xml")))
    for path in files:
        with io.open(path, encoding="utf-8", errors="replace") as handle:
            match = HEADER.search(handle.read())
        attrs = match.group(1) if match else ""
        t, f, e = counter(attrs, "tests"), counter(attrs, "failures"), counter(attrs, "errors")
        total += t
        failures += f
        errors += e
        if f or e or t == 0:
            bad.append("%s (tests=%d failures=%d errors=%d)" % (os.path.basename(path), t, f, e))
    print("[tests] %d result files, %d tests, %d failures, %d errors" % (len(files), total, failures, errors))
    for line in bad:
        print("[tests]   problem: " + line)
    return 0 if files and failures == 0 and errors == 0 else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1]))
