import io
import stat
import subprocess
import sys
import zipfile

import numpy as np
import pytest
from conftest import EVAL, gt_poses, make_zip, tum_bytes

import submission
from submission import Report, ZipLimits, read_tum, validate, validate_path, zip_members

SEQS = submission.public_sequences()


def open_zip(data):
    return zipfile.ZipFile(io.BytesIO(data))


def members(data, **limits):
    report = Report()
    out = zip_members(open_zip(data), report, ZipLimits(**limits) if limits else ZipLimits())
    return out, report


def test_public_sequences():
    assert len(SEQS) == 30
    s = {x.slug: x for x in SEQS}['office__walk']
    assert s.t_start < s.t_end and s.length_m > 0


def test_plain_members_pass():
    out, report = members(make_zip({'a.tum': b'1 2 3', 'README.txt': b'hello'}))
    assert report.ok and len(out) == 2


def test_too_many_entries():
    _, report = members(make_zip({f'{i}.tum': b'x' for i in range(201)}))
    assert 'entries' in report.errors[0]


@pytest.mark.parametrize('name', ['../evil.tum', '/abs.tum', 'a//b.tum', 'dir\\b.tum'])
def test_bad_names(name):
    buf = io.BytesIO()
    with zipfile.ZipFile(buf, 'w') as zf:
        zf.writestr(zipfile.ZipInfo(name), b'1')
    out, report = members(buf.getvalue())
    assert not out and 'names must be' in report.errors[0]


def test_links_rejected():
    buf = io.BytesIO()
    with zipfile.ZipFile(buf, 'w') as zf:
        info = zipfile.ZipInfo('link.tum')
        info.external_attr = (stat.S_IFLNK | 0o777) << 16
        zf.writestr(info, '/etc/passwd')
    out, report = members(buf.getvalue())
    assert not out and 'links' in report.errors[0]


def test_compression_bomb():
    out, report = members(make_zip({'zeros.tum': b'0' * (4 * 2**20)}))
    assert not out and 'compression ratio' in report.errors[0]


def test_member_and_total_size():
    rng = np.random.default_rng(0)
    data = make_zip({'a.tum': rng.bytes(5000), 'b.tum': rng.bytes(5000)})
    _, report = members(data, max_member_bytes=4000)
    assert all('larger than' in e for e in report.errors) and len(report.errors) == 2
    out, report = members(data, max_total_bytes=8000)
    assert not out and 'uncompressed' in report.errors[0]


def test_read_tum_sorts_dedups_normalizes():
    poses = read_tum(
        b'# comment\n100.1 1 2 3 0 0 0 1\n100 1 2 3 0 0 0 1.005\n100.1 9 9 9 0 0 0 1\n', 10
    )
    assert poses.shape == (2, 8)
    assert list(poses[:, 0]) == [100.0, 100.1]
    assert np.allclose(np.linalg.norm(poses[:, 4:], axis=1), 1)


@pytest.mark.parametrize(
    'data,msg',
    [
        (b'', 'no poses'),
        (b'100 1 2 3 0 0 1\n', 'columns'),
        (b'100 1 2 nan 0 0 0 1\n', 'non-finite'),
        (b'100 1 2 3 0 0 0 2\n', 'normalized'),
        (b'100 1 2 3 0 0 0 1 \xc3\xa9\n', 'ASCII'),
        (b'100 1 2 3 a 0 0 1\n', 'numbers'),
        (b'1 0 0 0 0 0 0 1\n' * 11, 'at most 10'),
    ],
)
def test_read_tum_errors(data, msg):
    with pytest.raises(ValueError, match=msg):
        read_tum(data, 10)


def test_validate_public_zip():
    data = make_zip(
        {
            'office__walk.tum': tum_bytes(gt_poses('office__walk')),
            'README.txt': b'x',
            'nonsense__seq.tum': b'1',
        },
        folder='results/',
    )
    report = validate(open_zip(data), SEQS)
    assert report.ok, report.errors
    assert report.files == {'office__walk': 'results/office__walk.tum'}
    assert any('not a sequence' in w for w in report.warnings)
    assert any('29 sequences without' in w for w in report.warnings)


def test_validate_errors():
    poses = gt_poses('office__walk')
    late = poses.copy()
    late[:, 0] += 1e4
    cases = {
        'dataset clock': make_zip({'office__walk.tum': tum_bytes(late)}),
        'one folder': make_zip(
            {'a/office__walk.tum': tum_bytes(poses), 'b/office__spins.tum': tum_bytes(poses)}
        ),
        'No trajectory': make_zip({'README.txt': b'x'}),
        'columns': make_zip({'office__walk.tum': b'1 2 3\n'}),
    }
    for msg, data in cases.items():
        report = validate(open_zip(data), SEQS)
        assert not report.ok and msg in ' '.join(report.errors), (msg, report.errors)


def test_validate_path(tmp_path):
    p = tmp_path / 'x.zip'
    p.write_bytes(b'not a zip')
    report = validate_path(p, SEQS)
    assert not report.ok and 'ZIP' in report.errors[0]
    p.write_bytes(make_zip({'office__walk.tum': tum_bytes(gt_poses('office__walk'))}))
    assert validate_path(p, SEQS).ok
    report = validate_path(p, SEQS, limits=ZipLimits(max_zip_bytes=100))
    assert not report.ok and 'compressed' in report.errors[0]


def test_load_sequences(tmp_path):
    p = tmp_path / 'sequences.tsv'
    p.write_text('slug\tt_start\tt_end\tlength_m\nfoo__bar\t100\t200\t50\n')
    (s,) = submission.load_sequences(p)
    assert (s.slug, s.t_start, s.t_end, s.length_m) == ('foo__bar', 100.0, 200.0, 50.0)


def run(script, *args):
    return subprocess.run(
        [sys.executable, str(EVAL / script), *map(str, args)], capture_output=True, text=True
    )


def test_make_and_check_submission(tmp_path):
    src = tmp_path / 'est'
    src.mkdir()
    for slug in ('office__walk', 'tunnel__car_through'):
        (src / f'{slug}.tum').write_bytes(tum_bytes(gt_poses(slug, dt=0.5)))
    (src / 'notes.txt').write_text('ignored')
    out = tmp_path / 'sub.zip'
    r = run('make_submission.py', '-o', out, src)
    assert r.returncode == 0, r.stdout + r.stderr
    with zipfile.ZipFile(out) as zf:
        assert sorted(zf.namelist()) == ['office__walk.tum', 'tunnel__car_through.tum']
    r = run('check_submission.py', out)
    assert r.returncode == 0 and 'OK: 2 of 30' in r.stdout, r.stdout


def test_make_submission_from_runs(tmp_path):
    d = tmp_path / 'runs' / 'os1_32-real-rolling' / 'office__walk'
    d.mkdir(parents=True)
    (d / 'mola_lio.tum').write_bytes(tum_bytes(gt_poses('office__walk', dt=0.5)))
    out = tmp_path / 'sub.zip'
    r = run(
        'make_submission.py',
        '-o',
        out,
        '--runs',
        tmp_path / 'runs',
        '--variant',
        'os1_32-real-rolling',
        '--method',
        'mola_lio',
    )
    assert r.returncode == 0, r.stdout + r.stderr
    assert zipfile.ZipFile(out).namelist() == ['office__walk.tum']


def test_check_submission_rejects(tmp_path):
    p = tmp_path / 'bad.zip'
    p.write_bytes(make_zip({'office__walk.tum': b'100 1 2\n'}))
    r = run('check_submission.py', p, '--json')
    assert r.returncode == 1 and '"errors"' in r.stdout
