# Same checks as `continuous.ui --check-config`, without the `-m unloading_sim.workbench` command line
# that the measurement queues' field-UI guard matches.
import json, sys
from pathlib import Path
from unloading_sim.workbench.single_carton import ui as single_ui
from unloading_sim.workbench.continuous.ui import config_issues, job_settings
from unloading_sim.workbench.continuous.job import apply_to_config
import unloading_sim
config = single_ui.load(Path(sys.argv[1]))
problems = config_issues(config)
if not problems:
    apply_to_config(config)
print(json.dumps(dict(src=unloading_sim.__file__, single_carton_issues=single_ui.issues(config), continuous_job_issues=problems,
                      continuous_job=None if problems else job_settings(config), plan_validity_s=config.get('plan_validity_s')),
                 ensure_ascii=False, indent=1, default=str))
