"""Journal-local repair, never a campaign recovery or native operation."""
import json
import os
import pytest
from journal_windows_v2 import Journal,encode,digest

pytestmark=pytest.mark.skipif(os.name!='nt',reason='Versioned journal requires Windows OS locking')


@pytest.mark.parametrize('stage',['after_prepare','after_append','after_status','after_cleanup'])
def test_repair_pending_event_exactly_once_and_preserve_counts(tmp_path,stage):
    def fail(point):
        if point==stage:raise RuntimeError('injected_stop')
    journal=Journal(tmp_path,fault=fail);journal.counts['endpoint_calls']=3
    journal.last_state={'fixture_only':True,'M':None,'A':None,'J':None}
    with pytest.raises(RuntimeError):journal.write('fixture_receipt',operation_id='synthetic')
    repaired=Journal(tmp_path);before=(tmp_path/'progress.jsonl').read_bytes()
    status=(tmp_path/'status.json').read_bytes()
    for _ in range(2):repaired.recover()
    assert (tmp_path/'progress.jsonl').read_bytes()==before
    assert (tmp_path/'status.json').read_bytes()==status
    assert len(before.splitlines())==1 and repaired.sequence==1
    assert repaired.counts['endpoint_calls']==3 and repaired.last_state==journal.last_state
    assert not (tmp_path/'journal_pending.json').exists()


def test_prepared_partial_append_is_repaired_not_redispatched(tmp_path):
    def stop(point):
        if point=='after_prepare':raise RuntimeError('stop')
    with pytest.raises(RuntimeError):Journal(tmp_path,fault=stop).write('fixture_receipt')
    p=json.loads((tmp_path/'journal_pending.json').read_bytes())['payload']
    raw=encode(p['row'])+b'\n';(tmp_path/'progress.jsonl').write_bytes(raw[:len(raw)//2])
    assert Journal(tmp_path).sequence==1
    assert (tmp_path/'progress.jsonl').read_bytes()==raw


@pytest.mark.parametrize('mutation',['truncated','duplicate_line','hash','status'])
def test_corrupt_or_duplicate_receipt_rejected(tmp_path,mutation):
    Journal(tmp_path).write('fixture_receipt');path=tmp_path/'progress.jsonl';raw=path.read_bytes()
    if mutation=='truncated':path.write_bytes(raw[:-1])
    elif mutation=='duplicate_line':path.write_bytes(raw+raw)
    elif mutation=='hash':
        row=json.loads(raw);row['operation_id']='tampered';path.write_bytes(encode(row)+b'\n')
    else:
        path=tmp_path/'status.json';status=json.loads(path.read_bytes());status['last_progress']['kind']='wrong';path.write_bytes(encode(status))
    with pytest.raises(ValueError,match='journal_'):Journal(tmp_path)


def test_invalid_pending_intent_hash_does_not_publish_event(tmp_path):
    def stop(point):raise RuntimeError('stop')
    with pytest.raises(RuntimeError):Journal(tmp_path,fault=stop).write('fixture_receipt')
    path=tmp_path/'journal_pending.json';value=json.loads(path.read_bytes());value['sha256']='0'*64;path.write_bytes(encode(value))
    with pytest.raises(ValueError,match='journal_intent_integrity_mismatch'):Journal(tmp_path)
    assert not (tmp_path/'progress.jsonl').exists()


def test_genuinely_new_duplicate_event_is_not_silently_deduplicated(tmp_path):
    journal=Journal(tmp_path)
    journal.write('fixture_receipt',operation_id='same');journal.write('fixture_receipt',operation_id='same')
    assert journal.sequence==2 and len((tmp_path/'progress.jsonl').read_bytes().splitlines())==2
    assert Journal(tmp_path).sequence==2  # event-log repair is not provider/action idempotency


def test_writer_lock_excludes_second_writer(tmp_path):
    first=Journal(tmp_path);second=Journal(tmp_path)
    with first._writer():
        with pytest.raises(OSError):second.write('blocked')
    assert not (tmp_path/'progress.jsonl').exists()
    second.write('allowed');assert second.sequence==1
