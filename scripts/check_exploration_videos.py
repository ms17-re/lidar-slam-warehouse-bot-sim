"""Validate rendered videos and save a representative frame for visual inspection."""
import json
import subprocess
import sys
from pathlib import Path
folder=Path(sys.argv[1]);results=[]
for path in sorted(folder.glob('comparison_*.mp4')):
    raw=subprocess.check_output(['ffprobe','-v','error','-select_streams','v:0',
        '-show_entries','stream=width,height,codec_name,nb_frames:format=duration',
        '-of','json',str(path)],text=True)
    data=json.loads(raw);stream=data['streams'][0]
    assert stream['codec_name']=='h264'
    assert int(stream['nb_frames'])==181
    assert 30<float(data['format']['duration'])<31
    results.append(dict(file=path.name,**data))
assert len(results)==2
subprocess.run(['ffmpeg','-v','error','-ss','10','-i',str(folder/results[0]['file']),
                '-frames:v','1','-y',str(folder/'demo_frame.png')],check=True)
(folder/'video_audit.json').write_text(json.dumps(results,indent=2))
print(json.dumps(results,indent=2))
