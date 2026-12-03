"""Background conversion of one recorded episode (runs in a separate process).

bag  --(upstream bag2h5_converter.convert_to_h5)-->  raw .h5
raw  --(upstream syncronize_data.sample_and_sync_h5)-->  synced .h5 (temp)
synced --(autorec.qc.trim_and_qc)-->  final  <processed_dir>/<episode_id>.h5

The upstream functions are reused unchanged so the output is exactly what the
course pipeline (rwr_il) expects.
"""
from __future__ import annotations

import contextlib
import importlib
import importlib.util
import shutil
import time
import traceback
from pathlib import Path


def _load_upstream(name: str):
    """Import faive_system.src.logger.<name>, falling back to the installed ROS script."""
    try:
        return importlib.import_module(f"faive_system.src.logger.{name}")
    except Exception:
        from ament_index_python.packages import get_package_prefix
        path = Path(get_package_prefix("logger")) / "lib" / "logger" / f"{name}.py"
        spec = importlib.util.spec_from_file_location(f"_upstream_{name}", path)
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        return mod


def process_episode(job: dict) -> dict:
    """job: episode_id, bag_dir, raw_dir, processed_dir, log_file, keep_raw,
    sampling_freq, logger_cfg (dict with topics_and_types / keys_and_topics),
    qc_cfg (dict), meta (dict)."""
    from autorec.qc import trim_and_qc

    t0 = time.time()
    ep = job["episode_id"]
    bag = Path(job["bag_dir"])
    raw = Path(job["raw_dir"]) / f"{ep}.h5"
    proc_dir = Path(job["processed_dir"])
    synced = proc_dir / f".{ep}.synced.h5"
    final = proc_dir / f"{ep}.h5"
    report = {"episode_id": ep, **job["meta"]}
    log_path = Path(job["log_file"])
    log_path.parent.mkdir(parents=True, exist_ok=True)
    try:
        with open(log_path, "a") as log, contextlib.redirect_stdout(log), contextlib.redirect_stderr(log):
            print(f"\n===== {ep} =====", flush=True)
            b2h = _load_upstream("bag2h5_converter")
            sync = _load_upstream("syncronize_data")
            raw.parent.mkdir(parents=True, exist_ok=True)
            proc_dir.mkdir(parents=True, exist_ok=True)
            b2h.convert_to_h5(input_bag_path=str(bag), output_h5_path=str(raw))
            shutil.rmtree(bag, ignore_errors=True)
            cfg = job["logger_cfg"]
            sync.sample_and_sync_h5(cfg["keys_and_topics"], cfg["topics_and_types"], str(raw),
                                    str(synced), job["sampling_freq"], False, None)
            report.update(trim_and_qc(synced, final, job["meta"], job["qc_cfg"]))
            synced.unlink(missing_ok=True)
            if not job["keep_raw"]:
                raw.unlink(missing_ok=True)
            if not report.get("ok", False) and final.exists():
                bad = proc_dir.parent / (proc_dir.name + "_rejected")
                bad.mkdir(exist_ok=True)
                final.replace(bad / final.name)
                report["file"] = str(bad / final.name)
            print(report, flush=True)
    except Exception as e:  # never kill the pool; report instead
        report.update(ok=False, errors=[f"conversion failed: {e!r}"], traceback=traceback.format_exc())
        synced.unlink(missing_ok=True)
    report["convert_s"] = round(time.time() - t0, 1)
    return report
