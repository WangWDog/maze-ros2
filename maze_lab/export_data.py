"""Collect explicit inputs and data only, without system package copies."""
import csv,hashlib,json,zipfile
from pathlib import Path
root=Path('comparison')
rows=list(csv.DictReader((root/'trials.csv').open()))
assert len(rows)==12
manifest={}
with zipfile.ZipFile('Maze-data.zip','w',compression=zipfile.ZIP_DEFLATED,compresslevel=6) as z:
    def include(src,dst):
        b=Path(src).read_bytes()
        z.writestr(dst,b)
        manifest[dst]=hashlib.sha256(b).hexdigest()
    for name in ('summary.csv','trials.csv','comparison.png','status.csv'):
        include(root/name,name)
    for name in ('maze-slam.pgm','maze-slam.yaml'):
        include(Path('../maps')/name,name)
    for name in ('survey.png','maze.metrics.json','before.metrics.json'):
        include(Path('fill01')/name,name)
    for item in rows:
        d=root/item['trial']
        for name in ('path.csv','trajectory.csv','costmap.npz','inputs.sha256','result.json','run.log','gz.log','stop.log','map.txt'):
            include(d/name,'raw/'+d.name+'/'+name)
    for d in ('survey02','fill01'):
        for name in ('survey.csv','progress','gz.log'):
            include(Path(d)/name,'raw/'+d+'/'+name)
    for name in ('before.yaml','before.pgm','restore.log'):
        include(Path('fill01')/name,'raw/fill01/'+name)
    for name in ('astar_ws8.py','LICENSE.ws8','nav.yaml','config.py','trial.sh','matrix.sh','run.sh','overlay.sh','survey.py','bench.py','route.py','extra.py','geometry.py','assess.py','tests.py','plots.py','metrics.py','validate.py','graph.sh','snapshot.sh','restore.sh','lab.sh','RUN.md','export_data.py','finalcheck.sh'):
        include(name,'source/maze_lab/'+name)
    for name in ('simulate.sh','relocate_dock.sh','prepare_mission.py','environment.sh','maze.sh','replay.sh','sim_drive_relay.py','nav2-rpp.yaml','tools/gz','maps/official-spawn.yaml'):
        include('../'+name,'source/'+name)
    for name in ('slam.yaml','localization.yaml'):
        include('/opt/ros/jazzy/share/turtlebot4_navigation/config/'+name,'reference/'+name)
    z.writestr('manifest.json',json.dumps(manifest,indent=2))
print(len(manifest),'files')
