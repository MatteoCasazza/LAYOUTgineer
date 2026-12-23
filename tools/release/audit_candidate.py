"""Local release audit. Emits locators/categories only, never matched secret values."""
import argparse,collections,hashlib,json,os,re,subprocess,tarfile,zipfile
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2]
PATTERNS={
 'provider_token':re.compile(r'\b(?:AIza[0-9A-Za-z_-]{30,}|gh[pousr]_[0-9A-Za-z]{30,}|github_pat_[0-9A-Za-z_]{30,}|sk-(?:proj-)?[0-9A-Za-z_-]{24,})\b'),
 'private_key':re.compile(r'-----BEGIN (?:RSA |EC |OPENSSH |DSA )?PRIVATE KEY-----'),
 'credential_url':re.compile(r'https?://[^\s/@:]+:[^\s/@]+@',re.I),
 'personal_absolute_path':re.compile(r'(?:[A-Za-z]:(?:\\+|/+)Users(?:\\+|/+)(?!Public\b|Default\b|<)[^\s/\\"\'<>]+|/Users/[^\s/"\'<>]+)',re.I),
 'email_address':re.compile(r'(?<![A-Za-z0-9_.+-])[A-Za-z0-9][A-Za-z0-9_.+-]*@[A-Za-z0-9.-]+\.[A-Za-z]{2,}(?![A-Za-z0-9_])'),
 'credential_literal_review':re.compile(r'''(?i)\b(?:api_key|password|access_token|backup_key|recovery_key|client_secret)["']?\s*[:=]\s*["']([^"'\r\n]{8,})["']'''),
}
PLACEHOLDER=re.compile(r'(?i)dummy|fake|example|fixture|test|mock|redact|placeholder|your_|environment|api_key|^x+$|^secret$')
def sha(data):return hashlib.sha256(data).hexdigest()
def git(*args):return subprocess.check_output(['git',*args],cwd=ROOT)
def scan(data,location):
 if b'\x00' in data:return []
 text=data.decode('utf-8-sig',errors='replace');rows=[]
 for kind,pattern in PATTERNS.items():
  for m in pattern.finditer(text):
   if kind=='credential_literal_review' and PLACEHOLDER.search(m.group(1)):continue
   if kind=='email_address' and m.group(0).lower().endswith(('@example.com','@example.org','@localhost.local','@users.noreply.github.com')):continue
   rows.append(dict(location=location,line=text.count('\n',0,m.start())+1,kind=kind))
 return rows

def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True);p.add_argument('--artifact',type=Path,action='append',default=[]);a=p.parse_args();out=a.output.resolve()
 if not out.is_relative_to(ROOT/'outputs/phase4f'):p.error('Use a NEW Phase4F output directory')
 out.mkdir(parents=True,exist_ok=False)
 tracked=[x for x in git('ls-files','-z').decode().split('\0') if x];untracked=[x for x in git('ls-files','--others','--exclude-standard','-z').decode().split('\0') if x]
 ignored=[x for x in git('ls-files','--others','--ignored','--exclude-standard','-z').decode().split('\0') if x]
 findings=[];files=[]
 for name in sorted(set(tracked+untracked)):
  path=ROOT/name
  if not path.is_file():continue
  data=path.read_bytes();files.append(dict(path=name,bytes=len(data),sha256=sha(data),tracked=name in tracked));findings+=scan(data,'working_tree:'+name)
 objects={}
 for line in git('rev-list','--objects','--all').decode().splitlines():
  oid,_,name=line.partition(' ');objects[oid]=name
 process=subprocess.Popen(['git','cat-file','--batch'],cwd=ROOT,stdin=subprocess.PIPE,stdout=subprocess.PIPE)
 history=[];counts=collections.Counter();history_bytes=0;metadata=[]
 try:
  for oid,name in objects.items():
   process.stdin.write((oid+'\n').encode());process.stdin.flush();header=process.stdout.readline().decode().split();size=int(header[2]);data=process.stdout.read(size);assert process.stdout.read(1)==b'\n';kind=header[1];counts[kind]+=1
   if kind=='blob':
    history_bytes+=size;rows=scan(data,'git_blob:'+oid+':'+name);history+=rows
   elif kind=='commit':
    # Names/email are not emitted. Metadata presence is a review requirement.
    identities=re.findall(rb'^(?:author|committer) (.+?) <([^>]+)>',data,re.M)
    metadata.append(dict(commit=oid,identity_fields=len(identities),identity_metadata_present=bool(identities)))
    history+=scan(data.split(b'\n\n',1)[-1],'git_commit_message:'+oid)
 finally:
  process.stdin.close();process.stdout.close();process.wait()
 artifacts=[]
 for arg in a.artifact:
  path=arg.resolve();rows=[];members=[];excluded=[]
  if path.suffix=='.whl':
   with zipfile.ZipFile(path) as z:entries=[(n,z.read(n)) for n in z.namelist() if not n.endswith('/')]
  else:
   with tarfile.open(path) as t:entries=[(m.name,t.extractfile(m).read()) for m in t.getmembers() if m.isfile()]
  for name,data in entries:
   members.append(dict(path=name,bytes=len(data),sha256=sha(data)));rows+=scan(data,'artifact:'+path.name+':'+name)
   if any(x in ('models','assets','results','outputs','logs','.git') for x in Path(name).parts) or Path(name).name in ('.env','API_KEY.sh') or name.endswith(('.pem','.key','.pfx','.p12')):excluded.append(name)
  artifacts.append(dict(file=path.name,sha256=sha(path.read_bytes()),bytes=path.stat().st_size,members=members,findings=rows,forbidden_members=excluded))
 allrows=findings+history+[r for art in artifacts for r in art['findings']]
 hard=[r for r in allrows if r['kind'] in ('provider_token','private_key','credential_url')]
 report=dict(head=git('rev-parse','HEAD').decode().strip(),refs=git('for-each-ref','--format=%(refname)').decode().splitlines(),working_files=files,working_findings=findings,untracked_count=len(untracked),ignored_inventory=[dict(path=n,bytes=(ROOT/n).stat().st_size) for n in ignored if (ROOT/n).is_file()],history_object_counts=dict(counts),history_blob_bytes=history_bytes,history_findings=history,commit_identity_review=metadata,artifacts=artifacts,summary=dict(working_files=len(files),tracked_count=len(tracked),ignored_files=len(ignored),history_blobs=counts['blob'],commits=counts['commit'],findings_by_kind=dict(collections.Counter(r['kind'] for r in allrows)),high_confidence_secret_findings=len(hard),automatic_sharing_authorization=False),limitations=['Regex/local provenance review is not proof of absence of secrets or confidential data.','Commit identity and personal-path findings need explicit sharing review.','Unverified third-party rights are separate mandatory release gates.','All reachable refs are scanned; reflog/unreachable objects are not part of a normal push.'])
 (out/'audit.json').write_text(json.dumps(report,indent=2),encoding='utf-8');print(json.dumps(report['summary']));return 0
if __name__=='__main__':raise SystemExit(main())
