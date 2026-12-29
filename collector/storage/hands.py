"""Bounded-row-group capture tables, matching the provided hand/finger schemas."""
from collections import OrderedDict,deque
import csv
import json
import math
from pathlib import Path
import struct
from tempfile import TemporaryDirectory
import time

from .durability import flush_file, sync_path
from ..core.lower_hull import LowerHullClock
from ..core.recorder import atomic_json,atomic_json_records
from ..devices.fingertip import protocol as F
from ..devices.glove import protocol as G

NAN=float('nan')


class RowClock:
    def __init__(self):self.previous=None;self.unfolded=0;self.origin=0;self.epochs=0
    def update(self,value):
        delta=(value-self.previous)&0xffffffff if self.previous is not None else 0
        if self.previous is None or delta>=2**31:
            if self.previous is not None:self.epochs+=1
            self.unfolded=self.origin=value
        else:self.unfolded+=delta
        self.previous=value
        return (self.unfolded-self.origin)/1e6


class SeqUnwrapper:
    """Unwrap 15-bit or 16-bit wire sequence counters into monotonic int64."""
    def __init__(self):
        self.previous=None
        self.unfolded=0
        self.wraps=0

    def update(self,raw,bits):
        modulus=1<<bits
        mask=modulus-1
        val=raw&mask
        if self.previous is None:
            self.previous=val
            self.unfolded=val
            return self.unfolded
        delta=(val-self.previous)&mask
        if delta==0:
            return self.unfolded
        if delta<(modulus>>1):
            if val<self.previous:
                self.wraps+=1
            self.unfolded+=delta
            self.previous=val
            return self.unfolded
        # Genuine backward jump beyond half-period: do not fabricate a forward wrap.
        return self.unfolded-(modulus-delta)


def hand_schema(kind):
    import pyarrow as pa
    i,f,b,s=pa.int64(),pa.float32(),pa.bool_(),pa.large_string()
    vector=lambda size,dtype=f:pa.list_(dtype,size)
    if kind=='fingertip':
        return pa.schema([('frame_index',i),('timestamp',f),('device_timestamp_us',i),
            ('sequence',i),('imu_valid',b),('quat',vector(4)),('pressure_raw',vector(160,pa.int32())),
            ('pressure_force',vector(160)),('pressure_valid',b)])
    fields=[('episode_index',i),('frame_index',i),('timestamp',f),('task_index',i)]
    for name,size in [('stereo_left',84),('stereo_right',84),('hand_3d',126),('reprojection_error',2)]:
        fields.append(('observation.keypoints.'+name,vector(size)))
    fields += [('observation.keypoints.hand_0_present',b),('observation.keypoints.hand_1_present',b),
               ('observation.keypoints.hand_0_label',s),('observation.keypoints.hand_1_label',s),
               ('observation.keypoints.stage2',vector(2,b)),('observation.keypoints.propagated',vector(2,b)),
               ('action',vector(1)),('observation.keypoints.hand_3d_smoothed',vector(126))]
    for suffix,size in [('quaternion',64),('raw_physical_quaternion',64)]:
        if suffix=='raw_physical_quaternion':
            for side in ('left','right'):fields.append((f'observation.tactile.{side}_glove',vector(256)))
        for side in ('left','right'):fields.append((f'observation.imu.{side}.{suffix}',vector(size)))
    for side in ('left','right'):fields.append((f'observation.tactile.{side}_glove_raw',vector(256)))
    for suffix in ('raw_present_mask','raw_valid_mask'):
        for side in ('left','right'):fields.append((f'observation.imu.{side}.{suffix}',vector(16,b)))
    for side in ('left','right'):fields.append((f'observation.imu.{side}.device_timestamp_us',i))
    for side in ('left','right'):fields.append((f'observation.device.{side}.serial',s))
    for side in ('left','right'):fields.append((f'observation.imu.{side}.device_fps',f))
    return pa.schema(fields)


class _GloveBatchBuilder:
    """Pre-allocated NumPy + pre-built constant Arrow column builder (<1 ms GIL per flush)."""

    def __init__(self, capacity: int, side: str, serial: str, schema):
        import numpy as np
        import pyarrow as pa

        self.cap = capacity
        self.side = side
        self.other = 'right' if side == 'left' else 'left'
        self.schema = schema
        self._np = np
        self._pa = pa

        self.fi = np.empty(capacity, dtype=np.int64)
        self.ts = np.empty(capacity, dtype=np.float32)
        self.dev_ts = np.empty(capacity, dtype=np.int64)
        self.fps = np.empty(capacity, dtype=np.float32)
        self.masks = np.empty(capacity, dtype=np.uint16)
        self.quat = np.empty((capacity, 64), dtype=np.float32)
        self.pres = np.full((capacity, 256), np.nan, dtype=np.float32)
        self._bit_shifts = np.arange(16, dtype=np.uint16)

        f32, i64, b_t, s_t = pa.float32(), pa.int64(), pa.bool_(), pa.large_string()
        mine = 0 if side == 'left' else 1

        def fsl_f32(size, fill):
            return pa.FixedSizeListArray.from_arrays(
                pa.array(np.full(capacity * size, fill, dtype=np.float32), type=f32), size)

        def fsl_bool(size, fill):
            return pa.FixedSizeListArray.from_arrays(
                pa.array(np.full(capacity * size, fill, dtype=np.bool_), type=b_t), size)

        zeros_i64 = pa.array(np.zeros(capacity, dtype=np.int64), type=i64)
        neg1_i64 = pa.array(np.full(capacity, -1, dtype=np.int64), type=i64)
        nan_f32 = pa.array(np.full(capacity, np.nan, dtype=np.float32), type=f32)
        all_true = pa.array(np.ones(capacity, dtype=np.bool_), type=b_t)
        all_false = pa.array(np.zeros(capacity, dtype=np.bool_), type=b_t)
        empty_str = pa.array([''] * capacity, type=s_t)
        side_str = pa.array([side] * capacity, type=s_t)
        serial_str = pa.array([serial] * capacity, type=s_t)

        fsl_0_84 = fsl_f32(84, 0.0)
        fsl_nan_126 = fsl_f32(126, np.nan)
        fsl_nan_64 = fsl_f32(64, np.nan)
        fsl_nan_256 = fsl_f32(256, np.nan)
        fsl_false_2 = fsl_bool(2, False)
        fsl_false_16 = fsl_bool(16, False)

        self._const = {
            'episode_index': zeros_i64,
            'task_index': zeros_i64,
            'observation.keypoints.stereo_left': fsl_0_84,
            'observation.keypoints.stereo_right': fsl_0_84,
            'observation.keypoints.hand_3d': fsl_nan_126,
            'observation.keypoints.reprojection_error': fsl_f32(2, np.nan),
            'observation.keypoints.hand_0_present': all_true if mine == 0 else all_false,
            'observation.keypoints.hand_1_present': all_true if mine == 1 else all_false,
            'observation.keypoints.hand_0_label': side_str if mine == 0 else empty_str,
            'observation.keypoints.hand_1_label': side_str if mine == 1 else empty_str,
            'observation.keypoints.stage2': fsl_false_2,
            'observation.keypoints.propagated': fsl_false_2,
            'action': fsl_f32(1, 0.0),
            'observation.keypoints.hand_3d_smoothed': fsl_nan_126,
            'observation.imu.left.quaternion': fsl_nan_64,
            'observation.imu.right.quaternion': fsl_nan_64,
            'observation.tactile.left_glove': fsl_nan_256,
            'observation.tactile.right_glove': fsl_nan_256,
            f'observation.imu.{self.other}.raw_physical_quaternion': fsl_nan_64,
            f'observation.tactile.{self.other}_glove_raw': fsl_nan_256,
            f'observation.imu.{side}.raw_present_mask': fsl_bool(16, True),
            f'observation.imu.{self.other}.raw_present_mask': fsl_false_16,
            f'observation.imu.{self.other}.raw_valid_mask': fsl_false_16,
            f'observation.imu.{self.other}.device_timestamp_us': neg1_i64,
            f'observation.device.{side}.serial': serial_str,
            f'observation.device.{self.other}.serial': empty_str,
            f'observation.imu.{self.other}.device_fps': nan_f32,
        }

    def put(self, slot: int, frame_idx: int, ts_s: float, dev_ts_us: int,
            fps: float, quat_arr, mask_u16: int, pres_arr) -> None:
        self.fi[slot] = frame_idx
        self.ts[slot] = ts_s
        self.dev_ts[slot] = dev_ts_us
        self.fps[slot] = fps
        self.masks[slot] = mask_u16
        self.quat[slot] = quat_arr
        if pres_arr is not None:
            self.pres[slot] = pres_arr
        else:
            self.pres[slot].fill(self._np.nan)

    def build_table(self, n: int):
        np, pa = self._np, self._pa
        f32, i64, b_t = pa.float32(), pa.int64(), pa.bool_()
        valid_bools = ((self.masks[:n, None] >> self._bit_shifts) & 1).astype(np.bool_)
        dyn = {
            'frame_index': pa.array(self.fi[:n], type=i64),
            'timestamp': pa.array(self.ts[:n], type=f32),
            f'observation.imu.{self.side}.raw_physical_quaternion': pa.FixedSizeListArray.from_arrays(
                pa.array(self.quat[:n].ravel(), type=f32), 64),
            f'observation.tactile.{self.side}_glove_raw': pa.FixedSizeListArray.from_arrays(
                pa.array(self.pres[:n].ravel(), type=f32), 256),
            f'observation.imu.{self.side}.raw_valid_mask': pa.FixedSizeListArray.from_arrays(
                pa.array(valid_bools.ravel(), type=b_t), 16),
            f'observation.imu.{self.side}.device_timestamp_us': pa.array(self.dev_ts[:n], type=i64),
            f'observation.imu.{self.side}.device_fps': pa.array(self.fps[:n], type=f32),
        }
        if n == self.cap:
            arrays = [dyn[f.name] if f.name in dyn else self._const[f.name] for f in self.schema]
        else:
            arrays = [dyn[f.name] if f.name in dyn else self._const[f.name].slice(0, n) for f in self.schema]
        return pa.Table.from_arrays(arrays, schema=self.schema)


def _glove_table_from_rows(rows, side, serial, schema):
    """Build a 34-column glove PyArrow table via pre-allocated NumPy builder."""
    builder = _GloveBatchBuilder(len(rows), side, serial, schema)
    for idx, r in enumerate(rows):
        builder.put(idx, r[0], r[1], r[2], r[3], r[4], r[5], r[6])
    return builder.build_table(len(rows))


def _finger_table_from_rows(rows, schema):
    """Build a fingertip PyArrow table via NumPy without Python-object from_pylist overhead."""
    import numpy as np
    import pyarrow as pa

    n = len(rows)
    f32, i64, i32, b_t = pa.float32(), pa.int64(), pa.int32(), pa.bool_()
    quat_mat = np.empty((n, 4), dtype=np.float32)
    pres_mat = np.zeros((n, 160), dtype=np.int32)
    for idx, r in enumerate(rows):
        quat_mat[idx] = r[5]
        if r[6] is not None:
            pres_mat[idx] = r[6]
    cols = {
        'frame_index': pa.array(np.fromiter((r[0] for r in rows), dtype=np.int64, count=n), type=i64),
        'timestamp': pa.array(np.fromiter((r[1] for r in rows), dtype=np.float32, count=n), type=f32),
        'device_timestamp_us': pa.array(np.fromiter((r[2] for r in rows), dtype=np.int64, count=n), type=i64),
        'sequence': pa.array(np.fromiter((r[3] for r in rows), dtype=np.int64, count=n), type=i64),
        'imu_valid': pa.array(np.fromiter((r[4] for r in rows), dtype=np.bool_, count=n), type=b_t),
        'quat': pa.FixedSizeListArray.from_arrays(pa.array(quat_mat.ravel(), type=f32), 4),
        'pressure_raw': pa.FixedSizeListArray.from_arrays(pa.array(pres_mat.ravel(), type=i32), 160),
        'pressure_force': pa.FixedSizeListArray.from_arrays(
            pa.array(np.full(n * 160, np.nan, dtype=np.float32), type=f32), 160),
        'pressure_valid': pa.array(np.fromiter((r[7] for r in rows), dtype=np.bool_, count=n), type=b_t),
    }
    return pa.Table.from_arrays([cols[field.name] for field in schema], schema=schema)


def _fingertip_baseline(baseline, side, serial):
    if not baseline or not baseline.get('available'):
        return None
    baseline_serial = baseline.get('serial') or baseline.get('serial_number')
    baseline_side = baseline.get('side')
    if (baseline_serial and baseline_serial != serial) or (baseline_side and baseline_side != side):
        return None
    values = baseline.get('baseline')
    if (not isinstance(values, list) or len(values) != F.PRESSURE_COUNT
            or any(type(value) not in (int, float) or not math.isfinite(value) or value < 0
                   for value in values)):
        return None
    return baseline


class HandWriter:
    def __init__(self,root,kind,side,identity,config,compensation,wall_time,diagnostics_root=None,*,baseline=None,nominal_hz=None):
        import pyarrow.parquet as pq
        self.root=Path(root);self.root.mkdir(parents=True,exist_ok=True)
        self.kind,self.side,self.identity=kind,side,identity
        self.config,self.compensation,self.wall_time=config,compensation,wall_time
        self.baseline=dict(baseline) if isinstance(baseline,dict) else None
        self.force_model = None
        self._glove_force_ack = None
        self._glove_force_payload = None
        if kind == 'fingertip':
            serial = identity.get('usb_serial') or identity.get('serial') or ''
            self.baseline = _fingertip_baseline(self.baseline, side, serial)
        self._wire_filter=F.FingertipWireFilter(nominal_hz=nominal_hz) if kind=='fingertip' else None
        self.schema=hand_schema(kind)
        self.parquet=pq.ParquetWriter(
            self.root/'data.parquet',self.schema,
            compression='zstd',compression_level=1,use_dictionary=False)
        self._glove_builder=(
            _GloveBatchBuilder(
                self.config.row_group_rows,
                self.side,
                self.identity.get('usb_serial') or self.identity.get('serial') or '',
                self.schema,
            )
            if kind=='glove' else None
        )
        # Stagger right-hand first flush by half a row group so left & right hands never
        # compress/flush Parquet on the same millisecond.
        self._next_flush_rows=(
            self.config.row_group_rows//2
            if kind in ('glove','fingertip') and self.side=='right' and self.config.row_group_rows>=32
            else self.config.row_group_rows
        )
        self.raw=(self.root/'raw_stream.bin').open('xb',buffering=262144)
        self.anchors=(self.root/'host_time.bin').open('xb',buffering=262144)
        self.anchors.write(b'RVGLVTIM'+struct.pack('<II',1,16))
        self.host_handle=(self.root/'host_time.csv').open('x',newline='',buffering=262144)
        self.diagnostics=Path(diagnostics_root) if diagnostics_root is not None else None
        if self.diagnostics:self.diagnostics.mkdir(parents=True,exist_ok=True)
        self._temporary=None if self.diagnostics else TemporaryDirectory(prefix='.collector-corrections-',dir=self.root.parent)
        audit=self.diagnostics or Path(self._temporary.name)
        self.raw_host_handle=(audit/'raw_host_time.csv').open('x',newline='') if self.diagnostics else None
        self.host=csv.writer(self.host_handle)
        self.raw_host=csv.writer(self.raw_host_handle) if self.raw_host_handle else None
        self.host.writerow(['frame_index','device_timestamp_us','host_us'])
        if self.raw_host:self.raw_host.writerow(['frame_index','device_timestamp_us','host_us'])
        self.corrections_path=audit/'time_corrections.jsonl'
        self.corrections=self.corrections_path.open('x')
        self.clock=RowClock();self.seq_unwrapper=SeqUnwrapper();self.pending=OrderedDict();self.pressures=deque(maxlen=8)
        self._hull=LowerHullClock(
            nominal_ns_per_tick=1000.0,
            bits=32,
            window_len=768 if kind=='fingertip' else 512,
            warmup_s=3.0,
            max_slope_dev=0.03,
        )
        self._wall_offset_ns=None
        self.rows=[];self.count=self.raw_bytes=self.raw_reads=0;self.missing_pressure=0
        self.last_comp_version=None;self.last_imu_ts=None;self.last_fps=NAN
        self.first_host_us=None;self.last_host_us=None;self.host_us_nudged=0;self.last_ts_s=0.0
        self.unmatched_pressure=0;self.compensation_used=0
        self.recording_window=None
        self._last_fsync=time.monotonic()

    def wire(self,data,wall_ns,mono_ns):
        # v1 anchors refer to the START of each read block, not the end.
        if self._wire_filter is not None:
            for clean_data,clean_wall in self._wire_filter.feed(data,wall_ns):
                self.anchors.write(struct.pack('<qQ',clean_wall//1000,self.raw_bytes))
                self.raw.write(clean_data);self.raw_bytes+=len(clean_data);self.raw_reads+=1
            return
        self.anchors.write(struct.pack('<qQ',wall_ns//1000,self.raw_bytes))
        self.raw.write(data);self.raw_bytes+=len(data);self.raw_reads+=1

    def prime(self,packet):
        if self.kind!='glove':return
        frame=F.parse_frame(packet.payload)
        if frame.kind==F.TYPE_PRESSURE:
            values=G.unpack_pressure(frame.payload)[0]
            self.pressures.append((frame.timestamp_us,values))

    def packet(self,packet):
        frame=F.parse_frame(packet.payload)
        if self.kind == 'fingertip' and frame.kind == F.TYPE_PARAMETER:
            if self.force_model is None and (k := F.unpack_force_k(frame.payload)) is not None:
                self.force_model = {'formula': 'max(0,(adc-b)/k)', 'k': k}
            return
        if self.kind == 'glove' and frame.kind in (G.TYPE_PARAMETER, G.TYPE_COMMAND_ACK):
            self._read_glove_force_model(frame)
            return
        if frame.kind==F.TYPE_PRESSURE:
            values=(F.unpack_pressure(frame.payload, version=frame.version)
                    if self.kind=='fingertip' else G.unpack_pressure(frame.payload)[0])
            if self.kind=='glove':self.pressures.append((frame.timestamp_us,values))
            else:self.pending.setdefault(frame.timestamp_us,{})['pressure']=values
        elif frame.kind==F.TYPE_IMU:
            if self.kind=='glove':
                if len(frame.payload)!=G.IMU_PAYLOAD:raise ValueError('invalid glove IMU payload')
                valid=G.imu_valid_mask(frame.payload)
                np=self._glove_builder._np
                raw_q=np.frombuffer(frame.payload,dtype='<i2',count=64,offset=2).astype(np.float32)*(1.0/16384.0)
                # Reorder firmware WXYZ -> reference XYZW without altering values or channel order.
                quat=raw_q.reshape(16,4)[:,(1,2,3,0)].reshape(64)
                pressure=next((values for stamp,values in reversed(self.pressures)
                               if (frame.timestamp_us-stamp)&0xffffffff<2**31),None)
                self._glove(frame,packet,quat,valid,pressure)
            else:
                if F.timestamp_layout(frame.version)!=F.LAYOUT_ABSOLUTE:
                    raise ValueError('reference fingertip table requires absolute-edge firmware; raw recording is preserved')
                self.pending.setdefault(frame.timestamp_us,{})['imu']=(frame,packet)
        if self.kind=='fingertip':
            while self.pending:
                key,entry=next(iter(self.pending.items()))
                full='imu' in entry and 'pressure' in entry
                if not full and len(self.pending)<=self.config.row_group_rows*2:break
                self.pending.pop(key)
                if 'imu' in entry:self._finger(*entry['imu'],entry.get('pressure'))
                else:self.unmatched_pressure+=1

    def _read_glove_force_model(self, frame):
        if self.force_model is not None:
            return
        if frame.kind == G.TYPE_COMMAND_ACK:
            ack = G.parse_force_read_ack(frame.payload)
            if ack is None:
                return
            self._glove_force_ack = ack
        else:
            self._glove_force_payload = frame.payload

        if self._glove_force_ack is not None and self._glove_force_payload is not None:
            self.force_model = G.unpack_force_model(self._glove_force_payload, self._glove_force_ack)
            self._glove_force_ack = self._glove_force_payload = None

    def _finger(self,frame,packet,pressure):
        if len(frame.payload)!=10:raise ValueError('invalid fingertip IMU payload')
        mask,*quat=struct.unpack('<Hhhhh',frame.payload)
        seq_bits=F.sequence_bits(frame.version)
        seq_unwrapped=self.seq_unwrapper.update(frame.seq_raw,seq_bits)
        row=(self.count,self.clock.update(frame.timestamp_us),frame.timestamp_us,
             seq_unwrapped,bool(mask&1),[value/16384 for value in quat],
             pressure,pressure is not None)
        self._append(row,frame,packet,missing_pressure=(pressure is None))

    def _glove(self,frame,packet,quat,mask,pressure):
        if self.last_imu_ts is not None:
            delta=(frame.timestamp_us-self.last_imu_ts)&0xffffffff
            self.last_fps=1e6/delta if 0<delta<2**31 else NAN
        self.last_imu_ts=frame.timestamp_us
        ts_s=self.clock.update(frame.timestamp_us)
        slot=len(self.rows)
        self._glove_builder.put(slot,self.count,ts_s,frame.timestamp_us,self.last_fps,quat,mask,pressure)
        if pressure is None or len(pressure)==0:
            missing=True
        elif isinstance(pressure[0],int):
            missing=False
        else:
            missing=all(math.isnan(value) for value in pressure)
        self._append((self.count,ts_s),frame,packet,missing_pressure=missing)

    def _append(self,row,frame,packet,*,missing_pressure=False):
        self.missing_pressure+=int(missing_pressure)
        raw_wall_ns=int(self.wall_time(packet))
        raw_us=raw_wall_ns//1000
        mono_ns=int(getattr(packet,'host_ns',0) or 0)
        if mono_ns<=0:
            mono_ns=raw_wall_ns
        if self._wall_offset_ns is None:
            self._wall_offset_ns=raw_wall_ns-mono_ns
        fitted_mono_ns=self._hull.update(frame.timestamp_us,mono_ns)
        fitted_wall_us=(fitted_mono_ns+self._wall_offset_ns)//1000
        offset,version=self.compensation.snapshot() if self.compensation is not None else (0,0)
        if version!=self.last_comp_version:
            self.corrections.write(json.dumps({'first_row':self.count,'milliseconds':offset,'version':version})+'\n')
            self.last_comp_version=version
        self.compensation_used=offset
        if self.raw_host:self.raw_host.writerow([self.count,frame.timestamp_us,raw_us])
        host_us=fitted_wall_us+round(offset*1000)
        if self.last_host_us is not None and host_us<=self.last_host_us:
            host_us=self.last_host_us+1
            self.host_us_nudged+=1
        if self.first_host_us is None:
            self.first_host_us=host_us
        self.last_host_us=host_us
        self.last_ts_s=float(row[1])
        self.host.writerow([self.count,frame.timestamp_us,host_us])
        self.rows.append(row);self.count+=1
        if len(self.rows)>=self._next_flush_rows:
            self.flush()
            self._next_flush_rows=self.config.row_group_rows

    def flush(self, *, sync=False):
        if self.rows:
            n=len(self.rows)
            if self._glove_builder is not None:
                table=self._glove_builder.build_table(n)
            else:
                table=_finger_table_from_rows(self.rows,self.schema)
            self.parquet.write_table(table,row_group_size=n)
            self.rows.clear()
        fsync_s=getattr(self.config,'periodic_fsync_s',None)
        do_sync=sync or (fsync_s is not None and (time.monotonic()-self._last_fsync)>=fsync_s)
        if do_sync:
            self._last_fsync=time.monotonic()
        for handle in (self.raw,self.anchors,self.host_handle,self.raw_host_handle,self.corrections):
            if handle:
                flush_file(handle, sync=do_sync)

    def close(self):
        parquet_closed=False
        try:
            if self._wire_filter is not None:
                for clean_data,clean_wall in self._wire_filter.flush():
                    self.anchors.write(struct.pack('<qQ',clean_wall//1000,self.raw_bytes))
                    self.raw.write(clean_data);self.raw_bytes+=len(clean_data);self.raw_reads+=1
            for entry in self.pending.values():
                if 'imu' in entry:self._finger(*entry['imu'],entry.get('pressure'))
                else:self.unmatched_pressure+=1
            self.pending.clear();self.flush(sync=True);self.parquet.close();parquet_closed=True
            sync_path(self.root/'data.parquet')
            for handle in (self.raw,self.anchors,self.host_handle,self.raw_host_handle,self.corrections):
                if handle:handle.close()
            usb_serial=self.identity.get('usb_serial') or self.identity.get('serial') or ''
            firmware_version=self.identity.get('firmware') or ''
            channel_to_hand=({str(i):self.side for i in range(G.IMU_COUNT)}
                             if self.kind=='glove' else {'0':self.side})
            device_summary={'kind':'tactile_imu' if self.kind=='glove' else self.kind,
                            'side':self.side,'serial':usb_serial,
                            'usb_serial':usb_serial,'firmware_version':firmware_version,
                            'port':self.identity.get('port','')}
            metadata={'format':'rv_collect_fingertip/1' if self.kind=='fingertip' else 'rv_collect_hand_fields/1',
                'logical_side':self.side,'kind':'tactile_imu' if self.kind=='glove' else self.kind,
                'device_kind':self.kind,'take_index':self.config.take_index,'row_count':self.count,
                'parquet_file':'data.parquet','raw_stream':'raw_stream.bin','raw_stream_bytes':self.raw_bytes,
                'raw_capture_scope':('FSIN-grid filtered wire frames (spurious off-grid sync pulses/samples removed)'
                                     if self._wire_filter is not None
                                     else 'original transport read bytes, including parser-rejected bytes'),
                **({'raw_wire_filter':self._wire_filter.stats()} if self._wire_filter is not None else {}),
                'columns':[{'name':field.name,'type':str(field.type)} for field in self.schema],
                'quaternion_order':'XYZW' if self.kind=='glove' else 'WXYZ',
                'solved_columns_populated':False,'pressure_force_source':'not_computed',
                'uncomputed_fields':(['pressure_force'] if self.kind=='fingertip' else
                    [field.name for field in self.schema if field.name.startswith('observation.keypoints.')
                     and not field.name.endswith(('_present','_label'))
                     or field.name in ('observation.imu.left.quaternion','observation.imu.right.quaternion',
                                      'observation.tactile.left_glove','observation.tactile.right_glove')]),
                'phase_policy':'all SDK-delivered packets, including startup/drain; no destructive window trimming',
                'host_time_policy':'host_time.csv=lower_convex_hull(device_timestamp_us, CLOCK_MONOTONIC) mapped to CLOCK_REALTIME + configured compensation; original transport receive times in host_time.bin; no change to SDK sync_ns',
                'glove_compensation_ms':self.compensation_used,'compensation_history':'session.json:time_corrections',
                'raw_host_time_policy':'original receive Unix microseconds in host_time.bin, indexed by raw_stream.bin chunk offsets',
                'timestamp_policy':'device_timestamp_us is the original uint32; timestamp is epoch-relative seconds',
                'sequence_policy':('unwrapped monotonic int64 across 15/16-bit wire wraparound; original wire bytes preserved in raw_stream.bin'
                                   if self.kind=='fingertip' else 'not applicable'),
                'sequence_wraps':self.seq_unwrapper.wraps if self.kind=='fingertip' else 0,
                'device_clock_epochs':self.clock.epochs,'rows_without_pressure':self.missing_pressure,
                'unmatched_pressure':self.unmatched_pressure,'host_us_monotonic_adjustments':self.host_us_nudged,
                'device':self.identity,
                'sides':[self.side],'devices':{self.side:device_summary},
                'public_interfaces':['RawImuStream','TactileStream'] if self.kind=='glove' else ['FingertipImuStream','TactileStream'],
                'firmware_version':firmware_version,'channel_to_hand':channel_to_hand,
                'host_clock':{
                    'in_parquet':False,
                    'file':'host_time.csv',
                    'column':'host_us',
                    'unit':'us',
                    'clock_domain':'CLOCK_REALTIME',
                    'meaning':'Device-to-host mapped CLOCK_REALTIME wall clock; refer to session.json for mapping availability.',
                },
                'recording':{
                    'take_index':self.config.take_index,
                    'frame_count':self.count,
                    'duration_s':self.last_ts_s,
                    'rows_without_tactile':self.missing_pressure,
                    'raw_stream_bytes':self.raw_bytes,
                },
                'capture':{
                    'raw_stream':'raw_stream.bin',
                    'raw_stream_kept':True,
                    'raw_columns_populated':True,
                    'solved_columns_populated':False,
                    'packed_while_recording':True,
                },
                'timing':{
                    'host_clock':{
                        'available':self.count>0 and self.first_host_us is not None,
                        'file':'host_time.csv',
                        'clock_domain':'CLOCK_REALTIME',
                        # Legacy raw QC expects this wording. host_time_policy describes the fit.
                        'source':(
                            'host_time.bin, CLOCK_REALTIME read receipts; no fitting'
                            if round(self.compensation_used*1000)==0
                            else f'host_time.bin, CLOCK_REALTIME read receipts + '
                                 f'{round(self.compensation_used*1000)} us; no fitting'
                        ),
                        'lower_hull':self._hull.stats(),
                        'samples':self.count,
                        'anchors':self.count,
                        'first_host_us':self.first_host_us,
                        'last_host_us':self.last_host_us,
                    },
                }}
            if self.kind == 'fingertip':
                metadata['device'] = {**self.identity, 'serial': usb_serial}
            if self.force_model is not None:
                metadata['force_model'] = self.force_model
            if self.recording_window is not None:
                metadata['recording_window']=self.recording_window
                metadata['phase_policy']='common recording window applied before parquet/host_time export; raw_stream.bin retains original transport bytes'
            if self.baseline and self.baseline.get('available'):
                metadata['baseline']={'available':True,'file':'adc_baseline.json',
                    'samples':self.baseline.get('samples'),'method':self.baseline.get('method','median'),
                    'source':self.baseline.get('source','sdk_pre_capture_unloaded'),
                    'acquired_at_ms':self.baseline.get('acquired_at_ms')}
                metadata['adc_baseline']={
                    'file':'adc_baseline.json',
                    'schema_version':1,
                    'serial_number':usb_serial,
                    'samples':self.baseline.get('samples'),
                    'method':self.baseline.get('method','median'),
                }
            atomic_json(self.root/'meta.json',metadata)
            with self.corrections_path.open() as lines:
                atomic_json_records(self.root/'session.json',{**metadata,'side':self.side,'rows':self.count,
                    'raw_bytes':self.raw_bytes,'sample_fps':self.last_fps if math.isfinite(self.last_fps) else None},
                    'time_corrections',lines)
            if self.baseline and self.baseline.get('available'):
                raw_vals=self.baseline.get('baseline')
                shaped_baseline=raw_vals
                if self.kind=='glove' and isinstance(raw_vals,list) and len(raw_vals)==256 and not isinstance(raw_vals[0],list):
                    shaped_baseline=[raw_vals[r*16:(r+1)*16] for r in range(16)]
                baseline_doc={
                    'schema_version':1,
                    'serial_number':usb_serial,
                    'firmware_version':firmware_version,
                    **({'rows':16,'cols':16,'order':'row-major','adc_bits':12} if self.kind=='glove' else {}),
                    **self.baseline,
                    'baseline':shaped_baseline,
                }
                atomic_json(self.root/'adc_baseline.json',baseline_doc)
            else:atomic_json(self.root/'adc_baseline.json',{
                'available':False,'source':'not acquired','reason':'capture SDK does not invent an unloaded baseline'})
            return metadata
        finally:
            if not parquet_closed:
                try:self.parquet.close()
                except Exception:pass
            for handle in (self.raw,self.anchors,self.host_handle,self.raw_host_handle,self.corrections):
                if handle and not handle.closed:
                    try:handle.close()
                    except OSError:pass
            if self._temporary:
                try:self._temporary.cleanup()
                except OSError:pass
                self._temporary=None
