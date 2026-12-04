#!/usr/bin/python3
# Copyright 2026 Necati Çakacı
# SPDX-License-Identifier: GPL-2.0-or-later
"""Single-step test runner: runs the SingleStepTests 68000 vectors
(tb/step/SingleStepTests/v1) on the core under test, instruction file by
instruction file. Writes the results of the run as JSON
(build/step/single_step_results.json: what --only-failing reads) and a plain
text report (build/step/single_step_report.txt, or --report)."""

import os
import sys
import subprocess
import re
import json
import argparse
import concurrent.futures
from datetime import datetime
from dataclasses import dataclass, field, asdict

# xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
# Dynamically discover all available instruction targets from v1/ binaries
# xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
def discover_instructions():
    """Scan the v1/ directory for all .json.bin files and return sorted instruction names."""
    script_dir = os.path.dirname(os.path.abspath(__file__))
    v1_dir = os.path.join(script_dir, "SingleStepTests", "v1")
    if not os.path.isdir(v1_dir):
        print(f"Error: v1 directory not found at {v1_dir}")
        sys.exit(1)
    instructions = []
    for fname in os.listdir(v1_dir):
        if fname.endswith(".json.bin"):
            instr_name = fname[:-len(".json.bin")]  # strip ".json.bin"
            instructions.append(instr_name)
    # Sort: alphabetical, but group by base mnemonic
    instructions.sort(key=lambda x: (x.replace(".", "~"), x))  # ~ sorts after letters
    return instructions

TARGET_INSTRUCTIONS = discover_instructions()

# Project root resolved from script location: tb/step/../../ = project root
_SCRIPT_DIR  = os.path.dirname(os.path.abspath(__file__))
PROJECT_ROOT = os.path.normpath(os.path.join(_SCRIPT_DIR, "..", ".."))
STEP_BUILD   = "build/step"  # relative to PROJECT_ROOT, where the Makefile puts the testbench
REPORT_PATH  = os.path.join(PROJECT_ROOT, STEP_BUILD, "single_step_report.txt")   # --report
RESULTS_PATH = os.path.join(PROJECT_ROOT, STEP_BUILD, "single_step_results.json")

# xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
# ANSI color helpers (auto-disabled on non-tty)
# xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
_USE_COLOR = sys.stdout.isatty()

def _c(code, text):
    return f"\033[{code}m{text}\033[0m" if _USE_COLOR else text

def green(t):  return _c("32", t)
def red(t):    return _c("31", t)
def yellow(t): return _c("33", t)
def bold(t):   return _c("1", t)
def dim(t):    return _c("2", t)

# xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
# Data model
# xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
@dataclass
class InstructionResult:
    name: str
    status: str = "NOT RUN" # PASS | FAIL | ERROR | SKIP | NOT RUN
    passed: int = 0
    failed: int = 0
    total: int = 0
    elapsed: float = 0.0
    error_details: list = field(default_factory=list)
    categories: dict = field(default_factory=dict) # failure category -> failing cases
    fc_checked: int = 0         # accesses whose function code was checked
    fc_known: int = 0           # of them the known difference (see nx68_step_tb.v)
    time_checked: int = 0       # nx68_pace clock counts checked (NX68_PACE)
    time_exact: int = 0         # of them the 68000's
    sim_output: str = ""

# xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
# Toolchain helper
# xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
_VVP_CACHE = None

def get_vvp():
    """Resolve vvp from the Makefile so simulations run with the same toolchain
    that compiled the testbench.

    The Makefile takes vvp next to its iverilog (which may be given on the
    command line). Running the compiled testbench with a different vvp fails at
    runtime with "input file X can not be run with run time version Y", which
    surfaced here as every instruction reporting 'unknown error'.
    """
    global _VVP_CACHE
    if _VVP_CACHE:
        return _VVP_CACHE
    try:
        res = subprocess.run(
            "make -s print-VVP", shell=True, cwd=PROJECT_ROOT,
            stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True
        )
        resolved = res.stdout.strip().splitlines()[-1].strip() if res.stdout.strip() else ""
    except Exception:
        resolved = ""
    _VVP_CACHE = resolved or "vvp"
    return _VVP_CACHE

# xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
# Core: compile testbench once
# xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
def compile_testbench(fail_fast=False, debug=False):
    """Compile the testbench via Makefile. Returns True on success."""
    target = "step_tb_continue" if not fail_fast else "step_tb"
    compile_cmd = f"make {target}"
    print(f"  Compiling testbench ({target})...")
    res = subprocess.run(
        compile_cmd, shell=True, cwd=PROJECT_ROOT,
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True
    )
    if debug:
        print(res.stdout)
    if res.returncode != 0:
        print(f"  [ERROR] Testbench compilation failed:")
        print(res.stdout)
        return False
    print(f"  Compilation done.\n")
    return True

# xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
# Core: run a single instruction (assumes testbench already compiled)
# xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
def run_single_instruction(instr, max_tests, fail_fast=False, max_errors=3, debug=False):
    """Run a single instruction test and return an InstructionResult."""
    result = InstructionResult(name=instr)
    start_time = datetime.now()

    # Determine unique batch file path in RAM disk
    if os.path.isdir('/dev/shm'):
        batch_file_path = f"/dev/shm/test_cases_{instr}.txt"
    else:
        batch_file_path = f"/tmp/test_cases_{instr}.txt"

    # xxx Generate batch file xxx
    gen_cmd = (
        f"python3 tb/step/generate_batch.py "
        f"--instr {instr} --max {max_tests} --out {batch_file_path}"
    )
    res = subprocess.run(
        gen_cmd, shell=True, cwd=PROJECT_ROOT,
        stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True
    )
    if res.returncode != 0:
        result.status = "ERROR"
        result.error_details.append(f"Batch generation failed: {res.stderr.strip()}")
        result.elapsed = (datetime.now() - start_time).total_seconds()
        # cleanup
        try:
            if os.path.exists(batch_file_path): os.remove(batch_file_path)
        except Exception: pass
        return result

    # xxx Run simulation only xxx
    executable = f"{STEP_BUILD}/" + ("nx68_step_tb" if fail_fast else "nx68_step_continue_tb")
    plusargs = os.environ.get("NX68_STEP_PLUSARGS", "")
    sim_cmd = f"{get_vvp()} {executable} +BATCH_FILE={batch_file_path} {plusargs}"
    process = subprocess.Popen(
        sim_cmd, shell=True, cwd=PROJECT_ROOT,
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True
    )

    output_lines = []
    passed = 0
    failed = 0
    total = 0
    error_lines = []

    while True:
        line = process.stdout.readline()
        if not line:
            break
        output_lines.append(line)
        if debug:
            print(dim(f"  | {line}"), end="")

        # Parse summary counters
        m_passed = re.search(r"Passed Cases:\s*(\d+)", line)
        m_failed = re.search(r"Failed Cases:\s*(\d+)", line)
        m_total  = re.search(r"Loaded\s*(\d+)\s*test cases", line)
        m_cat    = re.search(r"CATEGORY\s+(\S+)\s+(\d+)", line)
        m_fc     = re.search(r"FC:\s*(\d+) accesses checked;\s*(\d+) fetches", line)
        m_time   = re.search(r"TIME:\s*(\d+) clock counts checked;\s*(\d+)", line)
        if m_time:
            result.time_checked, result.time_exact = int(m_time.group(1)), int(m_time.group(2))
        if m_cat:
            result.categories[m_cat.group(1)] = int(m_cat.group(2))
        if m_fc:
            result.fc_checked, result.fc_known = int(m_fc.group(1)), int(m_fc.group(2))

        if m_passed:
            passed = int(m_passed.group(1))
        if m_failed:
            failed = int(m_failed.group(1))
        if m_total:
            total = int(m_total.group(1))

        # Capture individual [FAIL] lines and trace dumps
        if "[FAIL]" in line or "PROTOCOL]" in line or "[CYCLE]" in line or "Post-Mortem Cycle Trace" in line:
            error_lines.append(line.strip())

    process.wait()
    elapsed = (datetime.now() - start_time).total_seconds()

    result.elapsed = elapsed
    result.total = total
    result.passed = passed
    result.sim_output = "".join(output_lines) if debug else ""

    # Cleanup temp batch file
    try:
        if os.path.exists(batch_file_path):
            os.remove(batch_file_path)
    except Exception:
        pass

    # Determine status
    if process.returncode != 0 and total == 0:
        result.status = "ERROR"
        result.failed = 0
        detail = error_lines[:max_errors] if max_errors > 0 else error_lines
        # Surface toolchain problems explicitly; they otherwise look like
        # every single instruction failing for no stated reason.
        joined = "".join(output_lines)
        if "can not be run with run time version" in joined:
            detail = ["Toolchain mismatch: the testbench was compiled with a "
                      "different iverilog than the vvp being used (" + get_vvp() + "). "
                      "Check IVERILOG/VVP in the Makefile."]
        elif not output_lines:
            detail = detail or ["Simulation produced no output (missing executable?)"]
        result.error_details = detail
        return result

    if failed > 0 or (total > 0 and passed < total):
        result.status = "FAIL"
        result.failed = failed if failed > 0 else (total - passed)
        # Collect error details
        if max_errors == 0:
            result.error_details = error_lines
        else:
            result.error_details = error_lines[:max_errors * 35] # Allow more lines to capture full trace dump
    else:
        result.status = "PASS"
        result.failed = 0

    return result

# xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
# Results: the JSON file (the state --only-failing reads) and the text report
# xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
def run_info(max_tests):
    """What a run was: comparison mode, cases per file, build options, time."""
    return {
        "mode": "lenient" if "+LENIENT" in os.environ.get("NX68_STEP_PLUSARGS", "") else "strict",
        "max_cases": max_tests,
        "defs": os.environ.get("NX68_DEFS", "").strip(),
        "timestamp": datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
    }


def results_json(results_map, run_list, info):
    """The results of the files of this run, as a JSON object."""
    data = {"timestamp": info["timestamp"], "instructions": {}}
    for instr in run_list:
        r = results_map[instr]
        data["instructions"][instr] = {
            "status": r.status,
            "passed": r.passed,
            "failed": r.failed,
            "total": r.total,
            "elapsed_seconds": round(r.elapsed, 2),
            "categories": r.categories,
            "fc_checked": r.fc_checked,
            "fc_known": r.fc_known,
            "time_checked": r.time_checked,
            "time_exact": r.time_exact,
            "error_details": r.error_details,
        }
    rs = [results_map[i] for i in run_list]
    total_cases = sum(r.total for r in rs)
    total_passed = sum(r.passed for r in rs)
    data["summary"] = {
        "total_instructions": len(run_list),
        "passed_instructions": len([r for r in rs if r.status == "PASS"]),
        "failed_instructions": len([r for r in rs if r.status == "FAIL"]),
        "total_cases": total_cases,
        "total_passed": total_passed,
        "success_rate": round(total_passed / total_cases * 100, 2) if total_cases > 0 else 0.0,
        "mode": info["mode"],
        "max_cases": info["max_cases"],
        "defs": info["defs"],
        "categories": category_totals(rs),
        "fc_checked": sum(r.fc_checked for r in rs),
        "fc_known": sum(r.fc_known for r in rs),
        "time_checked": sum(r.time_checked for r in rs),
        "time_exact": sum(r.time_exact for r in rs),
    }
    return data


def write_json(data, path):
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(data, f, indent=2, ensure_ascii=False)


def text_report(data):
    """The plain text report of a run: a line per instruction file, the totals."""
    s = data["summary"]
    lines = [f"nx68 single-step suite: {s['mode']}, up to {s['max_cases']} cases per file, "
             f"{data['timestamp']}",
             f"core under test: NX68_DEFS {s['defs'] or '(none)'}",
             "",
             f"{'instruction':<13} {'status':<8} {'cases':>6} {'passed':>7} {'failed':>7}  failing categories"]
    for instr, r in data["instructions"].items():
        cats = " ".join(f"{k}={v}" for k, v in sorted(r.get("categories", {}).items()))
        lines.append(f"{instr:<13} {r['status']:<8} {r['total']:>6} {r['passed']:>7} "
                     f"{r['failed']:>7}  {cats}".rstrip())
    n = data["instructions"].values()
    lines.append(f"{'total':<13} {'':<8} {s['total_cases']:>6} {s['total_passed']:>7} "
                 f"{s['total_cases'] - s['total_passed']:>7}")
    lines.append("")
    lines.append(f"files: {len(n)}, pass {sum(r['status'] == 'PASS' for r in n)}, "
                 f"fail {sum(r['status'] == 'FAIL' for r in n)}, "
                 f"error {sum(r['status'] == 'ERROR' for r in n)}, "
                 f"not run {sum(r['status'] == 'NOT RUN' for r in n)}")
    if s["categories"]:
        lines.append("failing cases by category (a case can fall in several): "
                     + " ".join(f"{k}={v}" for k, v in s["categories"].items()))
    lines.append(f"function codes: {s['fc_checked']} accesses checked against the 68000's, "
                 f"{s['fc_known']} fetched before a change of mode the 68000 reads after")
    if s.get("time_checked"):
        lines.append(f"clock counts: {s['time_checked']} of nx68_pace checked against approx(), "
                     f"{s['time_exact']} the 68000's")
    return "\n".join(lines) + "\n"


def write_report(data):
    os.makedirs(os.path.dirname(REPORT_PATH), exist_ok=True)
    with open(REPORT_PATH, "w", encoding="utf-8") as f:
        f.write(text_report(data))


def load_last_results():
    """The statuses of the last run (RESULTS_PATH), or None."""
    try:
        data = json.load(open(RESULTS_PATH, encoding="utf-8"))
        return {k: v["status"] for k, v in data["instructions"].items()}
    except (OSError, ValueError, KeyError):
        return None

# xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
# Terminal output
# xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
def print_header(mode_label, run_list):
    print()
    print(bold(f"nx68 single-step suite: {mode_label}"))
    print(f"  {len(run_list)} instruction files, started {datetime.now().strftime('%H:%M:%S')}")
    print()


def print_progress(index, total_count, result):
    """Print a single instruction result line."""
    tag = f"[{index}/{total_count}]"
    name_padded = result.name.ljust(18, '.')
    colour = {"PASS": green, "FAIL": red, "ERROR": red}.get(result.status, yellow)
    status = colour(result.status.ljust(7))
    counts = f"{result.passed}/{result.total}" if result.status in ("PASS", "FAIL") else "-"
    time_str = f"({result.elapsed:.1f}s)" if result.elapsed > 0 else ""

    print(f"  {tag} {name_padded} {status} {counts:>12}  {time_str}")

    # Error details
    for err in result.error_details:
        err_short = err[:120] + "..." if len(err) > 120 else err
        print(f"       {dim(err_short)}")
    remaining = result.failed - len(result.error_details)
    if result.error_details and remaining > 0:
        print(f"       {dim(f'... {remaining} more failing cases (--max-errors 0 for all)')}")


def print_summary(results_map, run_list, total_elapsed):
    """Print the final summary."""
    rs = [results_map[i] for i in run_list]
    count = {k: len([r for r in rs if r.status == k]) for k in ("PASS", "FAIL", "ERROR", "NOT RUN")}
    total_cases = sum(r.total for r in rs)
    total_passed = sum(r.passed for r in rs)
    case_rate = (total_passed / total_cases * 100) if total_cases > 0 else 0.0

    print()
    print(bold("summary"))
    print(f"  files:  {len(rs)}: pass {green(str(count['PASS']))}, fail {red(str(count['FAIL']))}, "
          f"error {red(str(count['ERROR']))}, not run {yellow(str(count['NOT RUN']))}")
    print(f"  cases:  {total_passed:,}/{total_cases:,} passed ({case_rate:.2f} %)")
    fc_checked = sum(r.fc_checked for r in rs)
    fc_known = sum(r.fc_known for r in rs)
    print(f"  FC:     {fc_checked:,} accesses checked against the 68000's; "
          f"{fc_known:,} fetched before a change of mode the 68000 reads after")
    time_checked = sum(r.time_checked for r in rs)
    if time_checked:
        time_exact = sum(r.time_exact for r in rs)
        print(f"  TIME:   {time_checked:,} nx68_pace clock counts checked against approx(); "
              f"{time_exact:,} ({100.0 * time_exact / time_checked:.2f} %) the 68000's")
    print(f"  time:   {total_elapsed:.1f} s")

    failed = [r for r in rs if r.status == "FAIL"]
    errors = [r for r in rs if r.status == "ERROR"]
    if failed:
        print()
        print(red("  failing files:"))
        for r in failed:
            print(f"    {r.name} ({r.passed}/{r.total} passed)")
    if errors:
        print()
        print(red("  files with errors:"))
        for r in errors:
            detail = r.error_details[0] if r.error_details else "unknown error"
            print(f"    {r.name}: {detail}")
    if not failed and not errors and count["PASS"] == len(rs):
        print()
        print(green(f"  all {count['PASS']} files pass"))

    totals = category_totals(rs)
    if totals:
        print()
        print("  failing cases by category (a case can fall in several):")
        for k, v in totals.items():
            print(f"    {k:<12} {v}")
    print()


def category_totals(results):
    """Sum failing-case counts per category over the given results."""
    totals = {}
    for r in results:
        for k, v in r.categories.items():
            totals[k] = totals.get(k, 0) + v
    return dict(sorted(totals.items(), key=lambda kv: -kv[1]))

# xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
# Main entry point
# xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
def main():
    parser = argparse.ArgumentParser(
        description="nx68 single-step test runner",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Examples:
  run_all_tests.py                          # the whole suite, carry on after a failure
  run_all_tests.py --strict                 # address-error frames compared in full too
  run_all_tests.py --instr MOVE.w CMP.w     # these files
  run_all_tests.py --only-failing           # the files that did not pass in the last run
  run_all_tests.py --stop-on-fail           # stop at the first failing file
  run_all_tests.py --max 100 --max-errors 5 # a quick run, more failure detail
  run_all_tests.py --json-report results.json
        """
    )
    parser.add_argument(
        "--instr", nargs="+", default=None,
        metavar="INSTR",
        help=f"Instruction file(s) to run (default: all). Choices: {', '.join(TARGET_INSTRUCTIONS)}"
    )
    parser.add_argument("--max", type=int, default=2500,
                        help="Max test cases per instruction (default: 2500, every case of a file)")
    parser.add_argument("--max-errors", type=int, default=3, help="Max error details to show per instruction (0=all)")
    parser.add_argument("--debug", action="store_true", help="Print verbose simulation output")
    parser.add_argument("--stop-on-fail", action="store_true", help="Stop at the first failing instruction file")
    parser.add_argument("--only-failing", action="store_true",
                        help="Run only the files that did not pass in the last run "
                             "(build/step/single_step_results.json)")
    parser.add_argument("--json-report", metavar="PATH", help="Also write the results as JSON to PATH")
    parser.add_argument("--no-report", action="store_true", help="Do not write the text report")
    parser.add_argument("--report", metavar="PATH",
                        help="text report to write (default: build/step/single_step_report.txt)")
    parser.add_argument("-j", "--jobs", type=int, default=None, help="Number of parallel jobs to run (default: CPU count)")
    parser.add_argument("--fail-fast", action="store_true", help="Stop simulation on the first failing test case")
    parser.add_argument("--strict", action="store_true",
                        help="Also compare the stacked PC, fault address and IR of address-error "
                             "frames, whose 68000 values depend on its microcode's timing; nx68 "
                             "approximates them, so some cases fail (default: lenient, they are "
                             "left out)")
    parser.add_argument("--from-json", metavar="PATH",
                        help="Only write the text report of a results JSON file, run nothing")
    args = parser.parse_args()
    global REPORT_PATH
    if args.report:
        REPORT_PATH = os.path.abspath(args.report)

    if args.from_json:
        write_report(json.load(open(args.from_json, encoding="utf-8")))
        print(f"  report: {REPORT_PATH}")
        return

    os.environ["NX68_STEP_PLUSARGS"] = "" if args.strict else "+LENIENT"
    mode_name = "strict" if args.strict else "lenient"

    # xxx Determine run list xxx
    if args.instr:
        for instr in args.instr:
            if instr not in TARGET_INSTRUCTIONS:
                print(f"Error: Unknown instruction '{instr}'. Valid choices: {', '.join(TARGET_INSTRUCTIONS)}")
                sys.exit(1)
        run_list = args.instr
    else:
        run_list = list(TARGET_INSTRUCTIONS)

    # xxx Only the files that did not pass in the last run xxx
    if args.only_failing:
        last = load_last_results()
        if last is None:
            print(f"Error: no results of a last run in {RESULTS_PATH}")
            sys.exit(1)
        run_list = [i for i in run_list if i in last and last[i] != "PASS"]
        if not run_list:
            print(green("\n  every file passed in the last run: nothing to run\n"))
            sys.exit(0)

    results_map = {instr: InstructionResult(name=instr) for instr in run_list}
    info = run_info(args.max)

    # xxx Determine mode label xxx
    if args.stop_on_fail:
        mode_label = f"{mode_name}, stop on the first failing file"
    elif args.only_failing:
        mode_label = f"{mode_name}, the files that did not pass in the last run"
    elif args.instr:
        mode_label = f"{mode_name}, {' '.join(args.instr)}"
    else:
        mode_label = f"{mode_name}, every file"

    print_header(mode_label, run_list)

    # xxx Compile testbench once xxx
    fail_fast_mode = args.fail_fast
    if not compile_testbench(fail_fast=fail_fast_mode, debug=args.debug):
        print(red("  testbench compilation failed"))
        sys.exit(2)

    def save():
        # after every file, so that a run cut short leaves its results
        data = results_json(results_map, run_list, info)
        write_json(data, RESULTS_PATH)
        if not args.no_report:
            write_report(data)
        return data

    # xxx Run tests xxx
    total_start = datetime.now()
    stopped_early = False

    # Determine parallel jobs
    jobs = args.jobs
    if jobs is None:
        try:
            jobs = len(os.sched_getaffinity(0))
        except AttributeError:
            jobs = os.cpu_count() or 1
    jobs = min(jobs, len(run_list))

    if jobs <= 1:
        print(f"  running the files one after another\n")
        for i, instr in enumerate(run_list, 1):
            result = run_single_instruction(instr, args.max, fail_fast=fail_fast_mode, max_errors=args.max_errors, debug=args.debug)
            results_map[instr] = result
            print_progress(i, len(run_list), result)
            save()

            if (args.stop_on_fail or fail_fast_mode) and result.status in ("FAIL", "ERROR"):
                print(f"\n  {red('stopped')} after the failure in '{instr}'")
                stopped_early = True
                break
    else:
        print(f"  running the files with {jobs} parallel workers\n")
        with concurrent.futures.ProcessPoolExecutor(max_workers=jobs) as executor:
            future_to_instr = {
                executor.submit(
                    run_single_instruction, instr, args.max, fail_fast_mode, args.max_errors, args.debug
                ): instr for instr in run_list
            }

            completed_count = 0
            for future in concurrent.futures.as_completed(future_to_instr):
                instr = future_to_instr[future]
                completed_count += 1
                try:
                    result = future.result()
                except Exception as exc:
                    result = InstructionResult(name=instr, status="ERROR")
                    result.error_details.append(f"Task generated an exception: {exc}")

                results_map[instr] = result
                print_progress(completed_count, len(run_list), result)
                save()

                if (args.stop_on_fail or fail_fast_mode) and result.status in ("FAIL", "ERROR"):
                    print(f"\n  {red('stopped')} after the failure in '{instr}'")
                    try:
                        executor.shutdown(wait=False, cancel_futures=True)
                    except TypeError:
                        executor.shutdown(wait=False)
                    stopped_early = True
                    break

    total_elapsed = (datetime.now() - total_start).total_seconds()

    # xxx Output xxx
    data = save()
    print_summary(results_map, run_list, total_elapsed)
    if not args.no_report:
        print(f"  report:  {REPORT_PATH}")
    print(f"  results: {RESULTS_PATH}")
    if args.json_report:
        write_json(data, args.json_report)
        print(f"  JSON:    {args.json_report}")
    print()

    # Exit code: 0 if all tested instructions passed, 1 otherwise
    any_fail = any(results_map[i].status in ("FAIL", "ERROR") for i in run_list)
    sys.exit(1 if any_fail or stopped_early else 0)


if __name__ == "__main__":
    main()
