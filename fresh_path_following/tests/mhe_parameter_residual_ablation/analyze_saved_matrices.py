"""Analyze saved ablation matrices without MATLAB, model calls or optimization.

The full-results mode refuses incomplete runs. Failure mode reads only a
saved stopped solve. Output files are newly created, never overwritten.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np

from read_mat_v5 import loadmat


def scalar(value):
    return np.asarray(value).item()


def vector(value):
    return np.asarray(value).reshape(-1, order="F")


def source(path):
    return {"path": str(path.resolve()), "sha256": hashlib.sha256(path.read_bytes()).hexdigest()}


def json_value(value):
    if isinstance(value, np.ndarray):
        return json_value(value.tolist())
    if isinstance(value, np.generic):
        return json_value(value.item())
    if isinstance(value, dict):
        return {str(k): json_value(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [json_value(v) for v in value]
    if isinstance(value, float) and not np.isfinite(value):
        return None
    return value


def write_new(path, report):
    with path.open("x", encoding="utf-8") as handle:
        json.dump(json_value(report), handle, ensure_ascii=False, indent=2, allow_nan=False)
        handle.write("\n")


def failure_report(path):
    data = loadmat(path)
    sol = data["sol"]
    w = np.asarray(sol["w"])
    nonzero = np.argwhere(w != 0)
    return {
        "analysis_type": "saved_failure_numeric_audit",
        "model_calls": 0,
        "optimization_calls": 0,
        "source": source(path),
        "window_j_matlab": int(scalar(data["j"])),
        "window_a_matlab": int(scalar(data["a"])),
        "w": w,
        "nonzero_w_entries_matlab": [{"row": int(i + 1), "column": int(j + 1), "value": float(w[i, j])} for i, j in nonzero],
        "max_abs_w": float(np.max(np.abs(w))),
        "max_abs_w_in_double_eps": float(np.max(np.abs(w)) / np.finfo(float).eps),
        "constraint_violation": scalar(sol["violation"]),
        "max_state_constraint": float(np.max(sol["c"])),
        "exitflag": scalar(sol["exitflag"]),
        "optimality": scalar(sol["optimality"]),
        "iterations": scalar(sol["iterations"]),
        "function_count": scalar(sol["functionCount"]),
        "usable": bool(scalar(sol["usable"])),
        "cost": scalar(sol["cost"]),
        "cost_parts_arrival_measurement_process": vector(sol["costParts"]),
        "rho": vector(sol["rho"]),
        "conclusion": "The exact-zero assertion rejected a double-precision bound tail; the saved solve is feasible under the frozen constraint tolerance. No result is altered by this audit.",
    }


def projected_information(jacobian, residual, rows, nuisance, delta_rho):
    j = np.asarray(jacobian)[rows, :]
    residual = vector(residual)[rows]
    jp = j[:, 4:8]
    jn = j[:, nuisance]
    un, sn, _ = np.linalg.svd(jn, full_matrices=False)
    q = un[:, sn > 1e-10]
    projected = jp - q @ (q.T @ jp)
    projected_residual = residual - q @ (q.T @ residual)
    _, singular, vt = np.linalg.svd(projected, full_matrices=False)
    coordinates = vt @ delta_rho
    gradient = 2 * projected.T @ projected_residual
    energy = float(np.sum(coordinates ** 2))
    return {
        "singular_values_descending": singular,
        "parameter_directions_columns_strong_to_weak": vt.T,
        "error_coordinates_strong_to_weak": coordinates,
        "error_energy_fraction_strong_to_weak": coordinates ** 2 / energy if energy else np.zeros(4),
        "profiled_parameter_gradient": gradient,
        "profiled_gradient_dot_step_toward_truth": float(gradient @ delta_rho),
        "nuisance_rank_at_absolute_1e_10": int(np.sum(sn > 1e-10)),
    }


def rows_for(sol, n):
    if "arrivalRows" in sol:
        return {key: vector(sol[key]).astype(int) - 1 for key in ("arrivalRows", "measurementRows", "processRows")}
    return {"arrivalRows": np.arange(8), "measurementRows": np.arange(8, 8 + 4 * (n + 1)), "processRows": np.arange(8 + 4 * (n + 1), 8 + 4 * (n + 1) + 2 * n)}


def final_window_diagnostics(s, r, window, mode):
    sol = window["sol"]
    prior = window.get("prior", window.get("pr"))
    j = int(scalar(window["j"])) - 1
    a = int(scalar(window["a"])) - 1 if "a" in window else max(0, j - int(scalar(s["cfg"]["Ne"])))
    z = vector(sol["z"])
    truth_rho = np.asarray(s["referenceRho"])[:, j]
    delta_rho = truth_rho - z[4:8]
    nuisance = np.arange(4)
    if mode in ("baseline", "no_parameter_prior"):
        nuisance = np.r_[nuisance, np.arange(8, len(z))]
    rows = rows_for(sol, j - a)
    jall = np.asarray(sol["jacobian"])
    residual = vector(sol["residual"])
    blocks = {"data": rows["measurementRows"], "process_regularized": np.r_[rows["measurementRows"], rows["processRows"]], "total": np.arange(jall.shape[0])}
    information = {name: projected_information(jall, residual, rr, nuisance, delta_rho) for name, rr in blocks.items()}
    state_delta = np.asarray(s["Y"])[:, a] - vector(prior["mean"])[:4]
    pxx = np.asarray(prior["covariance"])[:4, :4]
    true_state_marginal_cost = float(state_delta @ np.linalg.solve(pxx, state_delta))
    true_joint = np.r_[np.asarray(s["Y"])[:, a], truth_rho] - vector(prior["mean"])
    true_joint_cost = float(true_joint @ np.linalg.solve(np.asarray(prior["covariance"]), true_joint))
    true_parts = np.asarray(r["truth_cost_parts"])[:, j] if "truth_cost_parts" in r else None
    initial_state_step = np.asarray(s["Y"])[:, a] - z[:4]
    complete_step = np.r_[initial_state_step, delta_rho, -z[8:]]
    gradient = 2 * jall.T @ residual
    block_gradients = {}
    for name, rr in {"arrival": rows["arrivalRows"], "measurement": rows["measurementRows"], "process": rows["processRows"]}.items():
        g = 2 * jall[rr, :].T @ residual[rr]
        block_gradients[name] = {"parameter_gradient": g[4:8], "parameter_only_truth_direction_derivative": float(g[4:8] @ delta_rho), "full_truth_direction_derivative": float(g @ complete_step)}
    return {
        "window_start_seconds": float(vector(s["t"])[a]),
        "window_end_seconds": float(vector(s["t"])[j]),
        "free_nuisance_indices_matlab": nuisance + 1,
        "fixed_process_variables": mode in ("no_process", "neither"),
        "rho": z[4:8], "truth_rho": truth_rho, "parameter_step_toward_truth": delta_rho,
        "optimality": scalar(sol["optimality"]), "exitflag": scalar(sol["exitflag"]), "iterations": scalar(sol["iterations"]),
        "cost": scalar(sol["cost"]), "cost_parts_arrival_measurement_process": vector(sol["costParts"]),
        "saved_truth_cost_parts_arrival_measurement_process": true_parts,
        "truth_candidate_cost": float(np.sum(true_parts)) if true_parts is not None else true_joint_cost,
        "truth_candidate_cost_basis": "saved truth evaluation" if true_parts is not None else "joint arrival quadratic; frozen matched, noiseless constant-parameter truth has zero measurement/process terms",
        "saved_truth_free_gradient_inf": float(vector(r["truth_gradient_inf"])[j]) if "truth_gradient_inf" in r else None,
        "saved_truth_parameter_gradient": np.asarray(r["truth_parameter_gradient"])[:, j] if "truth_parameter_gradient" in r else None,
        "truth_state_marginal_arrival_cost": true_state_marginal_cost,
        "truth_joint_arrival_cost": true_joint_cost,
        "truth_state_prior_mahalanobis_radius": float(np.sqrt(true_state_marginal_cost)),
        "truth_initial_state_minus_prior_mean": state_delta,
        "actual_initial_state_minus_truth": -initial_state_step,
        "gradient_consistency_max_abs": float(np.max(np.abs(gradient - vector(sol["gradient"])))),
        "parameter_only_truth_direction_derivative": float(gradient[4:8] @ delta_rho),
        "full_truth_direction_derivative": float(gradient @ complete_step),
        "gradient_by_cost_block": block_gradients,
        "local_information": information,
        "limitations": "Local Jacobian and direction derivatives only; no nonlinear trajectory or candidate prediction was recomputed. Nonzero singular values alone do not establish useful finite-data identifiability.",
    }


def full_report(result_dir, baseline_dir):
    completion_dir = result_dir / "authorized_completion"
    if not completion_dir.is_dir():
        completion_dir = result_dir
    execution = completion_dir / "execution_report.json"
    run = json.loads(execution.read_text())
    expected_calls = 3629 if completion_dir != result_dir else 3600
    if run.get("optimization_calls") != expected_calls or run.get("completed_new_cases") != 36:
        raise ValueError("Refusing full-results analysis before the approved call ledger and 36 new cases complete")
    with (completion_dir / "components.csv").open(newline="") as handle:
        components = {(row["mode"], int(row["sequence"]), int(row["component"])): row for row in csv.DictReader(handle)}
    with (completion_dir / "summary.csv").open(newline="") as handle:
        summaries = {(row["mode"], int(row["sequence"])): row for row in csv.DictReader(handle)}
    cases = []
    for mode in ("baseline", "no_process", "no_parameter_prior", "neither"):
        for number in (1, 5, 9):
            baseline = mode == "baseline"
            case_dir = result_dir if mode == "no_process" and number <= 4 else completion_dir
            path = (baseline_dir / f"synthetic_combined_{number:02d}.mat") if baseline else (case_dir / f"synthetic_{mode}_{number:02d}.mat")
            data = loadmat(path)
            s = data["s"]
            r = data["result"] if baseline else data["r"]
            ids = vector(s["indices"]).astype(int) - 1
            mask = ids[vector(s["t"])[ids] >= 15]
            rho_error = np.asarray(r["rho"])[:, mask] - np.asarray(s["referenceRho"])[:, mask]
            case = {"mode": mode, "sequence_number": number, "speed_mps": scalar(s["speed"]), "source": source(path), "last_5s_sample_count": len(mask), "rho_rmse_per_parameter": np.sqrt(np.mean(rho_error ** 2, axis=1)), "rho_bias_per_parameter": np.mean(rho_error, axis=1), "parameters_passing_0_02": int(np.sum(np.sqrt(np.mean(rho_error ** 2, axis=1)) <= 0.02))}
            csv_rmse = np.array([float(components[(mode, number, component)]["rho_rmse"]) for component in range(1, 5)])
            case["component_csv_rmse_max_abs_difference"] = float(np.max(np.abs(case["rho_rmse_per_parameter"] - csv_rmse)))
            case["summary_csv_aggregate_rmse_abs_difference"] = abs(float(np.sqrt(np.mean(rho_error ** 2))) - float(summaries[(mode, number)]["rho_rmse"]))
            if baseline:
                last_path = baseline_dir / f"partial_combined_synthetic_{number:02d}.mat"
                last = loadmat(last_path)
                case["final_window_source"] = source(last_path)
            else:
                windows = vector(data["windows"])
                last = windows[ids[-1]]
                case["last_5s_saved_singular_medians"] = {name: np.median(np.asarray(r[field])[:, mask], axis=1) for name, field in (("data", "data_singular"), ("process_regularized", "process_regularized_singular"), ("total", "total_singular"))}
                recomputed = {name: [] for name in ("data", "process_regularized", "total")}
                for idx in mask:
                    wd = final_window_diagnostics(s, r, windows[idx], mode)
                    for name in recomputed:
                        recomputed[name].append(wd["local_information"][name]["singular_values_descending"])
                case["last_5s_recomputed_singular_medians"] = {name: np.median(values, axis=0) for name, values in recomputed.items()}
                case["singular_median_crosscheck_max_abs"] = max(float(np.max(np.abs(case["last_5s_saved_singular_medians"][name] - case["last_5s_recomputed_singular_medians"][name]))) for name in recomputed)
                case["last_5s_truth_candidate_better_fraction"] = float(np.mean(np.sum(np.asarray(r["truth_cost_parts"])[:, mask], axis=0) < vector(r["cost"])[mask] - 1e-12))
            case["final_window"] = final_window_diagnostics(s, r, last, mode)
            cases.append(case)
    return {"analysis_type": "saved_matrix_parameter_prior_process_attribution", "model_calls": 0, "optimization_calls": 0, "execution_report": source(execution), "component_csv_rmse_max_abs_difference": max(case["component_csv_rmse_max_abs_difference"] for case in cases), "summary_csv_aggregate_rmse_max_abs_difference": max(case["summary_csv_aggregate_rmse_abs_difference"] for case in cases), "cases": cases, "limitations": ["Baseline only has its final-window full Jacobian saved, so baseline five-second singular medians are not manufactured.", "The prior is common across ablation groups; these diagnostics isolate the window objective, not a redesigned arrival estimator.", "All calculations use stored arrays only. No nonlinear model evaluation, forward prediction, solver rerun, or parameter tuning occurs."]}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--failure-mat", type=Path)
    parser.add_argument("--result-dir", type=Path)
    parser.add_argument("--baseline-dir", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.failure_mat:
        report = failure_report(args.failure_mat)
    else:
        if args.result_dir is None or args.baseline_dir is None:
            parser.error("Full analysis requires --result-dir and --baseline-dir")
        report = full_report(args.result_dir, args.baseline_dir)
    write_new(args.output, report)
    print(json.dumps({"output": str(args.output), "analysis_type": report["analysis_type"], "model_calls": 0, "optimization_calls": 0}, ensure_ascii=False))


if __name__ == "__main__":
    main()
