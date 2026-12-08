from pathlib import Path

import ctypes as C

import struct

import subprocess

import binascii

ROOT=Path(__file__).resolve().parents[1]

out=ROOT/'build/telemetry_host.dll'

out.parent.mkdir(exist_ok=True)

subprocess.run(['gcc','-std=c99','-O2','-shared',str(ROOT/'App/Protocol/Src/robot_telemetry.c'),

               '-I',str(ROOT/'App/Protocol/Inc'),'-o',str(out)],check=True)

lib=C.CDLL(str(out))

class Sample(C.Structure):

    _fields_=[('meta',C.c_uint32*8),('value',C.c_float*24),('build',C.c_uint32),('us',C.c_uint32),

             ('iterations',C.c_uint32),('status',C.c_uint32),('mode',C.c_uint32),('max_us',C.c_uint32),('mean_us',C.c_uint32),('swing',C.c_float*2),('rate',C.c_float*2),('cpu_temp',C.c_float),('cpu_status',C.c_uint32),('override',C.c_uint32),('control_mode',C.c_uint32),('fallback_events',C.c_uint32)]

sample=Sample();sample.build=20261006;sample.us=1234;sample.iterations=160;sample.status=3;sample.mode=2;sample.max_us=4321;sample.mean_us=987

sample.cpu_temp=42.25;sample.cpu_status=1

sample.value[3]=.125;sample.value[4]=.25;sample.value[5]=.75;sample.value[17]=2.25

lib.RobotTelemetry_EncodeAnoPair.argtypes=[C.c_void_p,C.c_uint16,C.POINTER(Sample),C.c_uint32]

lib.RobotTelemetry_Encode.argtypes=[C.c_void_p,C.c_uint16,C.POINTER(Sample)]

frame=(C.c_uint8*136)()

for pair,expected in ((20,(-12500,75000)),(21,(75000,225000)),(22,(2026100600,123400)),(23,(123400,16000)),(24,(300,200)),(25,(432100,98700)),(26,(4225,100))):

    assert lib.RobotTelemetry_EncodeAnoPair(frame,136,C.byref(sample),pair)==22

    raw=bytes(frame[:22]);assert struct.unpack('<4i',raw[4:20])==(*expected,0,0)

    sc=ac=0

    for b in raw[:20]:sc=(sc+b)&255;ac=(ac+sc)&255

    assert raw[-2:]==bytes([sc,ac])

sample.control_mode=2;sample.fallback_events=5
assert lib.RobotTelemetry_EncodeAnoPair(frame,136,C.byref(sample),28)==22
assert struct.unpack('<4i',bytes(frame[4:20]))==(200,500,0,0)
assert lib.RobotTelemetry_EncodeAnoPair(frame,136,C.byref(sample),29)==0

assert lib.RobotTelemetry_Encode(frame,136,C.byref(sample))==136

before=bytes(frame);sample.build=0;sample.us=0;sample.cpu_temp=-999;sample.cpu_status=4

assert lib.RobotTelemetry_Encode(frame,136,C.byref(sample))==136 and bytes(frame)==before

assert int.from_bytes(before[-2:],'little')==binascii.crc_hqx(before[:-2],0xffff)

assert before[:6]==b'WL\x01\x01\x80\x00'

print('PASS: ANO 20/21 mapping, new timing/iteration/status groups22-25, signed channels/checksums, unchanged robot24 binary payload/CRC.')


# Local PD and LMPC remain independently visible on the only two channels.
sample.swing[0]=.015625;sample.swing[1]=.0078125
sample.value[13]=.00390625;sample.value[10]=.001953125;sample.value[11]=-.001953125
assert lib.RobotTelemetry_EncodeAnoPair(frame,136,C.byref(sample),27)==22
assert struct.unpack('<4i',bytes(frame[4:20]))==(781,390,0,0)
print('PASS: ANO 27 local PD/LMPC Tp decomposition, no extra wire fields.')
