from pathlib import Path
import json
def pool():
    entries=json.loads(Path(__file__).with_name('seeds.json').read_bytes())
    order=[1342,0,986,999,1043,1060,1099,1141]
    return {key:entries[str(key)]for key in order}
