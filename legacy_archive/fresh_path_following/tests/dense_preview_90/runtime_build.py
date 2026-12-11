"""Generate the sensor-only study harness from the same frozen Simulink controller."""
import hashlib
import json
from pathlib import Path

CODE = Path(__file__).resolve().parent
ROOT = CODE.parents[1]
RUNTIME = ROOT/"results/dense_preview_90/runtime"


def build():
    src = ROOT/"src"
    harness = RUNTIME/"harness"
    harness.mkdir(parents=True, exist_ok=True)
    files = {}

    def transform(origin, dest, substitutions):
        path = src / origin
        contents = path.read_text()
        for find, replace in substitutions:
            if contents.count(find) != 1:
                raise ValueError(f"Source mismatch in {origin}: {find}")
            contents = contents.replace(find, replace)
        output = harness / dest
        if not output.exists() or output.read_text() != contents:
            output.write_text(contents)
        for file in (path, output):
            files[str(file.relative_to(ROOT))] = hashlib.sha256(file.read_bytes()).hexdigest()

    transform("rl_td3_scenario_runner.m", "dense_runtime_runner.m", [
        ("function run = rl_td3_scenario_runner(", "function run = dense_runtime_runner("),
        ("fileparts(fileparts(mfilename('fullpath')))", "fileparts(fileparts(which('rl_td3_scenario_runner')))"),
        ('string(agent.schema_version) == "PFCS_RL_TD3_PREVIEW_POLICY_V1"',
         'ismember(string(agent.schema_version),["PFCS_RL_TD3_PREVIEW_POLICY_V1","PFCS_DENSE_90_POLICY"])'),
        ("scfg = sensor_config(sensorProfile);", """assert(isPreview && ismember(cfg.observation_dimension,[12 22]));
assert(numel(cfg.preview_times_s)==cfg.observation_dimension-9 && cfg.Ts==0.2);
if ~isfield(cfg,'runtime_max_step_s'), cfg.runtime_max_step_s=0.01; end
assert(ismember(cfg.runtime_max_step_s,[0.005 0.01]));
scfg = sensor_config(sensorProfile);"""),
        ("'rleval_policy_trace', 14", "'rleval_policy_trace', cfg.observation_dimension+2"),
        ('"OBS12_REQUESTED_INCREMENT_APPLIED_COMMAND"', 'compose("OBS%d_REQUESTED_INCREMENT_APPLIED_COMMAND",cfg.observation_dimension)'),
        ("controllerFunction = 'rl_td3_preview_controller_sfun';", "controllerFunction = 'dense_runtime_controller';"),
        ('["rl_td3_preview_controller_sfun","restored_shared_rl_controller_sfun"]',
         '["dense_runtime_controller","restored_shared_rl_controller_sfun"]'),
        ("'MaxStep', '0.01',", "'MaxStep', num2str(v.cfg.runtime_max_step_s),"),
        ("'MaxStep',0.01,", "'MaxStep',v.cfg.runtime_max_step_s,"),
    ])
    transform("rl_td3_preview_controller_sfun.m", "dense_runtime_controller.m", [
        ("function rl_td3_preview_controller_sfun(", "function dense_runtime_controller("),
        ("widths = [1, 30, 14];", "widths = [1, 30, block.DialogPrm(4).Data.observation_dimension+2];"),
        ("widths = [7, 7, 1, 45];", "widths = [7, 7, 1, b.DialogPrm(4).Data.observation_dimension+33];"),
        ("zeros(45,1)", "zeros(b.DialogPrm(4).Data.observation_dimension+33,1)"),
        ("rl_td3_preview_observation(", "dense_runtime_observation("),
        ("cached(32:45)", "cached(32:end)"),
    ])
    transform("rl_td3_preview_observation.m", "dense_runtime_observation.m", [
        ("function [obs, ref, state, enabled] = rl_td3_preview_observation(",
         "function [obs, ref, state, enabled] = dense_runtime_observation("),
        ("zeros(12, 1)", "zeros(cfg.observation_dimension, 1)"),
        ("zeros(3, 1)", "zeros(numel(cfg.preview_times_s), 1)"),
        ("for k = 1:3", "for k = 1:numel(cfg.preview_times_s)"),
    ])
    (RUNTIME / "harness_source_hashes.json").write_text(json.dumps(files, indent=2)+"\n")


if __name__ == "__main__":
    build()
