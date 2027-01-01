"""Start an isolated localhost world and exercise the Quest HTTP controls."""
import json
from pathlib import Path
import subprocess
import time
from urllib.request import Request, urlopen

launcher = Path(__file__).resolve().parents[2] / 'simulation/run_quest_sim.sh'


def until(predicate):
    deadline = time.monotonic() + 35
    while time.monotonic() < deadline:
        data = call()
        if predicate(data):
            return data
        time.sleep(.25)
    raise AssertionError(data.get('mission'))


def call(action=None, **args):
    body = json.dumps(dict(action=action, **args)).encode() if action else None
    request = Request(base + ('mission' if action else 'state'), data=body,
                      headers={'Authorization': 'Bearer ' + token, 'Content-Type': 'application/json'})
    return json.load(urlopen(request, timeout=5))


with subprocess.Popen([launcher, '--local'], stdout=subprocess.PIPE, text=True) as sim:
    try:
        print(sim.stdout.readline().strip())
        base, token = sim.stdout.readline().strip().split('#')
        assert base == 'http://127.0.0.1:8772/'
        assert b'sim-vr' in urlopen(base, timeout=5).read()
        ready = until(lambda d: d.get('preparation') and d.get('physics') and d.get('boat')
                      and d.get('tracker') and d.get('mission', {}).get('state') == 0)
        assert ready['harbor']['walls'] and ready['harbor']['buoys']
        assert {'task1', 'task3_1', 'task4'} <= {t['id'] for t in call('list')['tasks']}
        assert call('preview', task='task1')['points'][0][0] == '1.1'
        assert call('joy', enabled=False)['accepted']
        until(lambda d: not d.get('preparation') and '/joy' in d.get('lamp', {}).get('reason', '')
              and d['lamp']['blink'] and d.get('red'))
        assert 'error' in call('prepare', task='task1')
        assert call('joy', enabled=True)['accepted']
        until(lambda d: d.get('preparation') and d.get('yellow'))
        for task, mode in [('task1', 'mppi'), ('task3_1', 'pp')]:
            assert call(mode)['accepted']
            config = until(lambda d: d['tracker']['mode'] == mode)['tracker']
            assert call('tune', revision=config['revision'], name='reference_speed', value=.25)['accepted']
            ticket = call('prepare', task=task)
            assert call('start', task=task, token=ticket['token'])['accepted']
            active = until(lambda d: d['mission']['state'] == 5 and d.get('plan') and d.get('trail'))
            assert active['mission']['task'] == task and 'error' in call('se2')
            assert call('stop', execution=active['mission']['execution'])['accepted']
            until(lambda d: d['mission']['state'] == 0 and d.get('physics') and d.get('preparation'))
        print('PASS Quest VR simulation, runtime start/stop and tuning')
    finally:
        sim.terminate()
        sim.wait(timeout=25)
