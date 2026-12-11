#!/usr/bin/env python3
"""Checks a benchmark submission ZIP file with the code the server runs at upload time.

Without --sequences, the split is the public one (the sequences of this repository); for a
test set, pass the sequences.tsv that comes with its data. Exit code 1 if the server would
reject the file. Format: SUBMISSION.md.

Usage: check_submission.py submission.zip [--sequences sequences.tsv] [--json]
"""

import argparse
import json
import sys

import submission


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('zip')
    ap.add_argument('--sequences', help='TSV with slug, t_start, t_end (default: the public split)')
    ap.add_argument('--json', action='store_true', help='print the report as JSON')
    a = ap.parse_args()
    seqs = submission.load_sequences(a.sequences) if a.sequences else submission.public_sequences()
    report = submission.validate_path(a.zip, seqs)
    if a.json:
        print(json.dumps(report.as_dict(), indent=2))
    else:
        for e in report.errors:
            print(f'ERROR    {e}')
        for w in report.warnings:
            print(f'warning  {w}')
        verdict = 'OK' if report.ok else 'REJECTED'
        print(
            f'{verdict}: {len(report.files)} of {len(seqs)} sequences with a trajectory, '
            f'{len(report.errors)} errors, {len(report.warnings)} warnings.'
        )
    return 0 if report.ok else 1


if __name__ == '__main__':
    sys.exit(main())
