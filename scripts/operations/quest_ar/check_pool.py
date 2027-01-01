"""Test the authenticated, isolated pool replay using the private QR output file."""
import json
import math
from pathlib import Path
import ssl
import sys
import time
from urllib.error import HTTPError
from urllib.request import Request, urlopen

base, token = Path(sys.argv[1]).read_text().splitlines()[0].split('#')
assert base == 'https://192.168.1.1:8771/'
ctx = ssl.create_default_context(cafile=Path.home()/'.config/njord/quest-ar/wifi.pem')


def request(path, value=None, key=token):
    data = None if value is None else json.dumps(value).encode()
    req = Request(base+path, headers={'Authorization': 'Bearer '+key}, data=data)
    with urlopen(req, context=ctx, timeout=4) as res:
        if res.status != 204:
            return json.load(res)


state = request('state')
assert state['pool25'] and state['replay'] and state['canSeed']
assert len(request('map')[0]) == 6
seed = [1.739, -2.249, 1.569, 82.54]
for value, key, status in [(seed,'invalid',403), ([1,2],token,400), ([0,0,0,float('nan')],token,400)]:
    try:
        request('initial', value, key)
    except HTTPError as error:
        assert error.code == status
    else:
        raise AssertionError('Invalid request accepted')
request('initial', seed)
for _ in range(30):
    time.sleep(.2)
    data = request('state')
    if data.get('match') and data.get('boat') and data['initial'] == seed:
        assert len(data['boat']) == 4 and all(map(math.isfinite, data['boat']))
        assert math.dist(data['boat'][:3], seed[:3]) < 5
        print('PASS', data['match'])
        break
else:
    raise AssertionError('No valid registration with replay TF')
