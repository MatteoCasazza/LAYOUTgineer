"""Report native tests without changing their scientific assertions."""
import json
import os
assert os.environ.get("LAYOUTGINEER_NATIVE_GUARD_ACTIVE")=="1", "Native guard startup must succeed"
from pathlib import Path
import platform
import time
platform.uname()
import native_guard as guard
import pybullet as p
original_connect=p.connect

def direct_only(method,*args,**kwargs):
 if method!=p.DIRECT:guard.deny('GUI_connection','pybullet.connect')
 return original_connect(method,*args,**kwargs)
p.connect=direct_only

def no_dynamics(*args,**kwargs):guard.deny('unrequested_dynamics','pybullet.stepSimulation')
p.stepSimulation=no_dynamics
from google import genai

def no_provider(*args,**kwargs):guard.deny('VLM_provider','google.genai.Client')
genai.Client=no_provider
reports=[]

def pytest_runtest_logreport(report):
 if report.when=='call' or report.when in ('setup','teardown') and report.outcome!='passed':
  reports.append({'nodeid':report.nodeid,'phase':report.when,'outcome':report.outcome,
                  'duration_s':report.duration,'reason':str(report.longrepr) if report.outcome!='passed' else None})

def pytest_collectreport(report):
 if report.failed:reports.append({'nodeid':report.nodeid,'phase':'collection','outcome':'failed','duration_s':0.,'reason':str(report.longrepr)})

def pytest_sessionfinish(session,exitstatus):
 with (guard.OUT/'pytest_results.json').open('x',encoding='utf8') as stream:
  json.dump({'exit_status':exitstatus,'tests':reports,'guard_events':guard.EVENTS},stream,indent=2)
