"""Independent wire decoding and native-bus trace comparison for live PX4 tests."""
import math
import re
import struct

# MAVLink common.xml wire layouts and CRC_EXTRA values, pinned by the bridge.
EXTRA = {107: 108, 113: 124, 114: 237, 132: 85}


def decode_packet(packet, header, message):
    crc = 0xffff
    for byte in packet[1:header+packet[1]] + bytes([EXTRA[message]]):
        tmp = byte ^ (crc & 255)
        tmp ^= (tmp << 4) & 255
        crc = (crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)
    assert crc == struct.unpack_from('<H', packet, header+packet[1])[0], 'MAVLink CRC mismatch'
    payload = packet[header:header+packet[1]].ljust(80, b'\0')
    if message == 107:
        values = struct.unpack_from('<Q13fIB', payload)
        return dict(time=values[0], values=values[1:14], fields=values[14], id=values[15])
    if message == 113:
        v = struct.unpack_from('<QiiiHHHhhhHBB', payload)
        return dict(time=v[0], lat=v[1], lon=v[2], alt=v[3], eph=v[4], epv=v[5], speed=v[6],
                    vn=v[7], ve=v[8], vd=v[9], course=v[10], fix=v[11], satellites=v[12])
    if message == 114:
        v = struct.unpack_from('<QI5fIfhBB', payload)
        return dict(time=v[0], integration_us=v[1], flow=v[2:4], gyro=v[4:7],
                    distance_age_us=v[7], distance=v[8], temperature=v[9], id=v[10], quality=v[11])
    v = struct.unpack_from('<IHHHBBBB', payload)
    return dict(time_ms=v[0], min=v[1], max=v[2], distance=v[3], type=v[4], id=v[5], orientation=v[6])


def rounded(value, maximum=65535, minimum=0):
    return min(maximum, max(minimum, math.floor(value+.5) if value >= 0 else math.ceil(value-.5)))


def verify_routing(text, packets, expected_no_fix=False, expected_flow=False):
    hil = {p['time']: p for p in packets[107]}
    gps = {p['time']: p for p in packets[113]}
    distance = {p['time_ms']: p for p in packets[132]}
    flow = {p['time']: p for p in packets[114]}
    traces = re.findall(r'XOVIUM_PX4_INPUT (\w+) boundary=(\d+) sample=(\d+) values=([^\r\n]+)\r?\n', text)
    counts = dict.fromkeys(('imu','mag','baro','airspeed','gps','distance'), 0)
    if expected_flow:
        counts['optical_flow'] = 0
        assert len(flow) == len(packets[114]), 'Repeated optical-flow capture timestamp'
        assert all(b['time'] > a['time'] for a,b in zip(packets[114], packets[114][1:])), 'Optical-flow timestamps must increase'
    else:
        assert not flow, 'Unselected optical flow must not be sent'
    bits = {'imu': 0x3f, 'mag': 0x1c0, 'baro': 0x1a00, 'airspeed': 0x400}
    fresh = {}
    def close(a, b):
        assert math.isclose(a, b, rel_tol=1e-6, abs_tol=1e-7), (a,b)
    for kind, boundary, stamp, values in traces:
        boundary, stamp = int(boundary), int(stamp)
        if boundary not in hil:
            # A final log line can precede its in-flight socket write.
            continue
        data = list(map(float, values.split(',')))
        assert 0 < stamp <= boundary
        counts[kind] += 1
        if kind in bits:
            p = hil[boundary]
            assert p['id'] == 0 and p['fields'] & bits[kind] == bits[kind], p
            fresh[boundary] = fresh.get(boundary, 0) | bits[kind]
            indices, expected = {
                'imu': (range(6), data),
                'mag': (range(6,9), [v*10000 for v in data]),
                'baro': ((9,12,11), [data[0]/100, data[1]-273.15, data[2]] if len(data)==3 else []),
                'airspeed': ((10,), [data[0]/100]),
            }[kind]
            for i, wanted in zip(indices, expected):
                close(p['values'][i], wanted)
        elif kind == 'gps':
            p = gps[stamp]
            lat,lon,alt,vn,ve,vd,eph,epv,fix,sats = data
            for key, value in [('lat',lat*1e7), ('lon',lon*1e7), ('alt',alt*1000)]:
                assert p[key] == rounded(value, 2147483647, -2147483648), (key,p,value)
            for key, value in [('vn',vn*100), ('ve',ve*100), ('vd',vd*100)]:
                assert p[key] == rounded(value,32767,-32768), (key,p,value)
            assert (p['eph'],p['epv'],p['speed'],p['fix'],p['satellites']) == (rounded(eph*100),rounded(epv*100),rounded(math.hypot(vn,ve)*100),int(fix),int(sats)), p
            assert p['fix'] <= 1 if expected_no_fix else p['fix'] >= 3, p
        elif kind == 'optical_flow':
            assert expected_flow
            interval,x,y,gx,gy,gz,has_gyro,quality = data
            p = flow[stamp]
            assert p['integration_us'] == int(interval) > 0 and p['quality'] == int(quality)
            for actual,wanted in zip(p['flow'], (x,y)):
                close(actual,wanted)
            if has_gyro:
                for actual,wanted in zip(p['gyro'], (gx,gy,gz)):
                    close(actual,wanted)
            else:
                assert all(math.isnan(v) for v in p['gyro']), p
            assert p['distance'] < 0 and p['distance_age_us'] == 0, p
        else:
            lo,hi,value,device,orientation = data
            p = distance[stamp//1000]
            expected = rounded(value*100) if math.isfinite(value) else rounded(hi*100)+1 if value>0 else rounded(lo*100)-1
            assert (p['min'],p['max'],p['distance'],p['id'],p['orientation'],p['type']) == (rounded(lo*100),rounded(hi*100),expected,int(device),int(orientation),0), p
    assert all(count >= 50 for count in counts.values()), counts
    # Every selected native group is compared; idle groups must not set false
    # freshness. Ignore first/last traced boundary to avoid concurrent log flush.
    first, last = min(fresh), max(fresh)
    for boundary,p in hil.items():
        if first < boundary < last:
            assert p['fields'] == fresh.get(boundary,0), (boundary,p['fields'],fresh.get(boundary,0))
    route_status = {channel: dict(sensor_id=sid, state=state, sent=int(sent), source_time_us=int(t), age_seconds=float(age), diagnostic=diag)
        for channel,sid,state,sent,t,age,diag in re.findall(r'XOVIUM_PX4_ROUTE channel=(\S+) id=(\S+) state=(\S+) sent=(\d+) source_time_us=(\d+) age=([\d.]+) diagnostic=([^\r\n]*)',text)}
    assert len(route_status)==(7 if expected_flow else 6) and all(p['sent']>0 and p['state'] in ('Managed','Waiting') for p in route_status.values()), route_status
    return dict(compared_samples=counts, states=route_status, wire_crc_verified=True,
                no_fix_forwarded=expected_no_fix, freshness_masks_verified=True,
                optical_flow_quality_range=[min(p['quality'] for p in flow.values()),max(p['quality'] for p in flow.values())] if flow else [])
