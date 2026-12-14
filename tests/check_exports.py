"""Compare run_all exports with the committed reference in a clean clone."""
import csv
import io
import math
import pathlib
import subprocess

ROOT = pathlib.Path(__file__).resolve().parents[1]


def git(*args):
    return subprocess.check_output(["git", *args], cwd=ROOT, text=True)


def compare(path, reference):
    expected = list(csv.reader(io.StringIO(reference)))
    with (ROOT / path).open(newline="") as stream:
        actual = list(csv.reader(stream))
    if len(expected) != len(actual):
        raise ValueError(f"Changed row count in {path}")
    # Solver timing varies by host. Compare run length and budget only.
    timing = path.endswith("mpc_timing.csv")
    simulink = "pid_simulink_" in path
    tol = 1e-3 if simulink else 1e-8
    for i, (a, b) in enumerate(zip(expected, actual), 1):
        if len(a) != len(b):
            raise ValueError(f"Changed column count in {path} row {i}")
        for j, (x, y) in enumerate(zip(a, b), 1):
            if timing and i > 1 and 2 <= j <= 5:
                if not 0 < float(y) < math.inf:
                    raise ValueError("Invalid QP timing")
                continue
            if x == y:
                continue
            # Discrete flags, headings and names must match exactly.
            if expected[0][j-1] in {"ContactLost", "TravelLimitExceeded", "ok",
                                     "contact_flag", "Stable", "Selected"} or not math.isclose(
                    float(x), float(y), abs_tol=tol, rel_tol=tol):
                raise ValueError(f"{path} row {i} column {j}: expected {x}, got {y}")


if __name__ == "__main__":
    tables = git("ls-files", "report/tables/*.csv").splitlines()
    if not tables:
        raise SystemExit("Missing reference tables")
    for name in tables:
        compare(name, git("show", "HEAD:" + name))
    rows = "report/tables/comparison_rows.tex"
    if (ROOT / rows).read_text() != git("show", "HEAD:" + rows):
        raise ValueError("Report table rows differ")
    print(f"PASS: {len(tables)} CSV tables and the generated report rows.")
