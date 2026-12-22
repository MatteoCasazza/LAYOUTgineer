"""Optional runner-only timings; never changes checkpoint content or runtime files."""
from contextlib import contextmanager, ExitStack
from functools import wraps
import json
import os
from pathlib import Path
import time
from unittest.mock import patch

class Timings:
    def __init__(self,clock=time.perf_counter):
        self.clock=clock;self.started=clock();self.rows=[];self.stack=[]
    @contextmanager
    def span(self,name,**details):
        row={'phase':name,'parent':self.stack[-1]['phase'] if self.stack else None,
             'start_s':self.clock()-self.started,**details}
        self.stack.append(row);before=self.clock()
        try:yield row
        finally:
            row['wall_s']=self.clock()-before;self.stack.pop();self.rows.append(row)
    def wrap(self,name,fn):
        @wraps(fn)
        def measured(*a,**kw):
            with self.span(name):return fn(*a,**kw)
        return measured
    def report(self):
        totals={}
        for row in self.rows:
            value=totals.setdefault(row['phase'],{'calls':0,'inclusive_wall_s':0.})
            value['calls']+=1;value['inclusive_wall_s']+=row['wall_s']
        return {'schema':'case2_runner_phase_timing_v1','elapsed_s':self.clock()-self.started,
                'semantics':'Nested inclusive spans; do not sum parents and children.',
                'totals':totals,'spans':self.rows}

class TimedWriter:
    """Aggregate write time without storing one timing record per JSON chunk."""
    def __init__(self,stream,clock):self.stream=stream;self.clock=clock;self.calls=0;self.wall=0.;self.chars=0
    def write(self,value):
        before=self.clock()
        try:return self.stream.write(value)
        finally:self.wall+=self.clock()-before;self.calls+=1;self.chars+=len(value)

def timed_dump(book,original):
    def dump(value,stream,*a,**kw):
        writer=TimedWriter(stream,book.clock)
        with book.span('serialization.streaming_JSON_and_buffered_writes') as row:
            result=original(value,writer,*a,**kw)
        row.update(buffered_write_calls=writer.calls,characters=writer.chars,
            buffered_write_wall_s=writer.wall,
            encode_and_instrumentation_wall_s=max(0.,row['wall_s']-writer.wall),
            note='Per-chunk clock overhead is included; write time is buffered text IO, not physical disk latency.')
        return result
    return dump

def timed_sample(book,original):
    def sample(self,state,robot,task,phase,contact=False):
        name=('checkpoint.boundary_validation' if phase in ('resume_boundary','initial_HOME')
              else 'motion.replay_sample')
        with book.span(name,query_phase=phase):
            return original(self,state,robot,task,phase,contact)
    return sample

@contextmanager
def instrument(book,driver):
    """All patches are scoped; normal runner defaults and result bytes are unchanged."""
    from thesis.benchmarks.case2_cycle_v2 import CycleEngine
    with ExitStack() as stack:
        for obj,name,label in (
            (driver.checkpoints,'identity','checkpoint.current_identity'),
            (driver.checkpoints,'read','checkpoint.strict_read'),
            (driver.checkpoints,'restore','checkpoint.restore_history'),
            (driver.checkpoints,'capture','checkpoint.capture_history'),
            (driver.checkpoints,'write','checkpoint.atomic_save'),
            (driver.ParkingIO,'read','checkpoint.adapter_read'),
            (driver.ParkingIO,'write','checkpoint.adapter_save'),
            (driver.ParkingIO,'_remember','checkpoint.adapter_history_copy'),
            (driver.GeneralCycleSession,'__init__','scene.constructor'),
            (driver.GeneralCycleSession,'__enter__','scene.creation'),
            (driver.GeneralCycleSession,'__exit__','scene.cleanup'),
            (driver.GeneralCycleSession,'plan','motion.search'),
            (CycleEngine,'connect','motion.replay_connection'),
            (driver,'sha','input.file_sha256'),
            (driver,'fingerprint','input.payload_fingerprint'),
            (driver.checkpoints,'fingerprint','checkpoint.payload_fingerprint'),
            (json,'loads','load.JSON_decode'),(json,'dumps','serialization.JSON_string'),
            (Path,'read_text','load.file_read_text'),(Path,'read_bytes','load.file_read_bytes'),
            (os,'fsync','save.fsync'),(os,'replace','save.atomic_replace')):
            stack.enter_context(patch.object(obj,name,book.wrap(label,getattr(obj,name))))
        stack.enter_context(patch.object(json,'dump',timed_dump(book,json.dump)))
        stack.enter_context(patch.object(CycleEngine,'sample',timed_sample(book,CycleEngine.sample)))
        yield book
