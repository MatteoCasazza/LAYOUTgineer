"""Run only the recorded offline selectors with isolated outputs and guards."""
import datetime,json,os,pathlib,subprocess,sys
N=pathlib.Path(__file__).resolve().parents[1]
O=N/'outputs'/('offline_'+datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%dT%H%M%SZ'))
O.mkdir(parents=True,exist_ok=False)
plan=json.loads((N/'docs/migration/offline_nodeids.json').read_text('utf8'))
env=dict(os.environ);base=pathlib.Path(sys.executable).parent
env['PATH']=os.pathsep.join(map(str,[base,base/'Library/bin',base/'Scripts']))+os.pathsep+env.get('PATH','')
env['PYTHONPATH']=os.pathsep.join(map(str,[N/'tools',N/'src',N/'tests',N/'scripts/case2']))
env.update(PYTHONDONTWRITEBYTECODE='1',PYTEST_DISABLE_PLUGIN_AUTOLOAD='1',LAYOUTGINEER_NEW_ROOT=str(N),LAYOUTGINEER_SOURCE_ROOT=str(N.parent/'thesis'),LAYOUTGINEER_REPORT_ROOT=str(O))
for name in ['GEMINI_API','GEMINI_API_KEY','GOOGLE_API_KEY','OPENAI_API_KEY']:env.pop(name,None)
args=[sys.executable,'-B','-m','pytest','-p','no:cacheprovider','-p','offline_baseline_guard','--rootdir',str(N),'--basetemp',str(O/'pytest_tmp'),'--junitxml',str(O/'baseline.xml'),'-q',*plan['nodeids']]
raise SystemExit(subprocess.run(args,cwd=N,env=env).returncode)
