"""Stage both launchers in the fresh worktree. No live link is changed here."""
import hashlib
from pathlib import Path
import subprocess

here=Path.cwd()
old=Path('/home/jd/eco65-field/20261221-cfd36ce')
sha=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip()
if here.parent!=old.parent or here.name!='20261221-'+sha[:7]:
    raise SystemExit('run in the new field worktree')
for source, name, expected in [
    (old/'start-field.sh','start-field.sh','ed0fda97c7e12c9d8bda5ebfba301a36ea4f7072f39076a228685008755f7b16'),
    (old.parent/'start.sh','start.sh.staged','c880e2674792741bc3cdc334c8026658feccae4a811c5d242b6c76a10a374454')]:
    if hashlib.sha256(source.read_bytes()).hexdigest()!=expected:
        raise SystemExit('review updated launcher before staging')
    text=source.read_text().replace(old.name,here.name).replace('cfd36ce4',sha[:8])
    text=text.replace('20261218_merged_lift','20261221_layered_lift')
    text=text.replace('GitHub feat/v0.6-eco65-ubuntu-real-integration','本地 codex/eco65-field-layered-20261221')
    text=text.replace('分层抓取及模拟升降仅用于离线回放，真机入口禁用。','启用分层抓放，按升降板实测停稳高度规划，禁止自动换层升降。')
    text=text.replace('真机不启用离线分层抓取。','分层抓放只用实测停稳高度，自动换层升降关闭。')
    text=text.replace('压力只记录，批内不复拍','压力仅记录，缺少吸放确认时不直达下一箱，批内不复拍')
    text=text.replace('压力仅记录，批内不复拍','压力仅记录，缺少吸放确认时不直达下一箱，批内不复拍')
    text=text.replace('20261218-ed7b5b3-slow/start-field.sh',old.name+'/start-field.sh')
    if name=='start-field.sh':
        text=text.replace('20261221_layered_lift\nelse', '''20261221_layered_lift
  echo "分层抓放已启用。按实测停稳高度规划，自动换层升降关闭。"
else''')
        start=text.index('if ! "$PY" -m unloading_sim.workbench.continuous.ui')
        end=text.index('if [ "$LIFT" -eq 1 ] &&',start)
        text=text[:start]+'''if ! REPORT=$("$PY" -m unloading_sim.workbench.continuous.ui --config "$CFG" --check-config); then
  echo "配置检查失败，未启动界面。"; exit 1
fi
if "$PY" -c 'import json,sys; r=json.load(sys.stdin); errors=r["single_carton_issues"]+r["continuous_job_issues"]; [print(e) for e in errors]; sys.exit(bool(errors))' <<< "$REPORT"; then
  echo "配置检查通过"
elif [ "${#UNCAL[@]}" -gt 0 ] || { [ "$LIFT" -eq 1 ] && [ ! -f "$T/outputs/workbench/lift_calibration.local.json" ]; }; then
  echo "配置仍需标定，规划不可用。"
  if [ "$CHECK_ONLY" -eq 1 ]; then exit 1; fi
else
  echo "配置检查失败，未启动界面。"; exit 1
fi
'''+text[end:]
    path=here/name
    with path.open('x') as stream:
        stream.write(text)
    path.chmod(source.stat().st_mode)
    subprocess.run(['bash','-n',str(path)],check=True)
