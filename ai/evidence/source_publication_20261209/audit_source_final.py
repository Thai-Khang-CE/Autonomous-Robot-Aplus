from pathlib import Path
import subprocess,json,re,collections,hashlib
root=Path.cwd();d=root/"ai/evidence/source_publication_20261209"
allpaths=subprocess.check_output(["git","ls-files","--cached","--others","--exclude-standard","-z"]).decode().split("\0")
code_ext={".py",".sh",".bash",".zsh",".ps1",".psm1",".c",".cc",".cpp",".cxx",".h",".hpp",".hh",".hxx",".cmake",".proto",".patch",".diff",".yaml",".yml",".sdf",".urdf",".xacro",".xml",".toml",".ini",".cfg",".ts",".js",".em",".pgm",".md"}
excluded_dirs={"build","install","log","logs","CMakeFiles","__pycache__",".git",".pytest_cache","site-packages",".venv","venv","node_modules","dist"}
artifact_ext={".zip",".pt",".pth",".pkl",".onnx",".so",".a",".o",".bin",".dll",".exe",".pyc",".d",".make"}
names={"CMakeLists.txt","Makefile","COLCON_IGNORE","LICENSE","LICENSE.txt","COPYING","NOTICE"}
selected=[]
for name in sorted(set(p for p in allpaths if p)):
 p=Path(name)
 if not p.is_file() or any(x in excluded_dirs for x in p.parts[:-1]):continue
 if any(x.startswith(("install_","build_","colcon_")) for x in p.parts[:-1]):continue
 if p.suffix in artifact_ext:continue
 if p.suffix==".xml" and b"<testsuite" in p.read_bytes()[:512]:continue
 include=name in {".gitattributes","SOURCE_SNAPSHOT.md"} or name.startswith(("ai/src/","ai/scripts/","ai/tests/","ai/configs/","ai/docs/","src/","third_party/"))
 if name.startswith("ai/evidence/"):include=p.suffix in code_ext or p.name in names
 if include:selected.append(name)
rules={
 "github_token":rb"(?:gh[pousr]_[A-Za-z0-9]{30,255}|github_pat_[A-Za-z0-9_]{30,255})",
 "openai_key":rb"sk-(?:proj-)?[A-Za-z0-9_-]{40,255}",
 "aws_access_key":rb"(?:AKIA|ASIA)[A-Z0-9]{16}",
 "private_key":rb"-----BEGIN (?:RSA |EC |OPENSSH |DSA )?PRIVATE KEY-----",
 "credential_url":rb"https?://[^\s/:@]{2,100}:[^\s/@]{4,200}@",
}
compiled={k:re.compile(v) for k,v in rules.items()}
findings=[];oversized=[]
def scan(data,label):
 for rule,pattern in compiled.items():
  for match in pattern.finditer(data):
   findings.append(dict(path=label,rule=rule,line=data.count(b"\n",0,match.start())+1,match="REDACTED"))
for name in selected:
 data=Path(name).read_bytes();scan(data,name)
 if len(data)>90*1024*1024:oversized.append(name)
objects=subprocess.check_output(["git","rev-list","--objects","origin/main..HEAD"])
rows=subprocess.check_output(["git","cat-file","--batch-check=%(objectname) %(objecttype) %(objectsize) %(rest)"],input=objects).decode().splitlines()
blobs={}
for row in rows:
 x=row.split(" ",3)
 if len(x)==4 and x[1]=="blob":blobs[x[0]]=(int(x[2]),x[3])
batch=subprocess.check_output(["git","cat-file","--batch"],input=("".join(k+"\n" for k in blobs)).encode())
offset=0
while offset<len(batch):
 end=batch.index(b"\n",offset);head=batch[offset:end].decode().split();size=int(head[2])
 data=batch[end+1:end+1+size];offset=end+2+size
 scan(data,"history:"+blobs[head[0]][1])
 if size>90*1024*1024:oversized.append("history:"+blobs[head[0]][1])
report=dict(selected_count=len(selected),selected_bytes=sum(Path(p).stat().st_size for p in selected),
 groups=dict(collections.Counter("/".join(p.split("/")[:2]) for p in selected)),
 outgoing_historical_commits=int(subprocess.check_output(["git","rev-list","--count","origin/main..HEAD"])),
 outgoing_historical_blob_count=len(blobs),historical_bytes=sum(x[0] for x in blobs.values()),
 findings=findings,oversized=oversized,scan_scope="recognized credential patterns in selected files plus all newly outgoing historical blobs",
 limits="Pattern scan plus staged review; not a mathematical guarantee of no secret",
 author="nvviet05 <nvviet05@gmail.com>",coauthor_trailer_allowed=False)
with (d/"audit_final.json").open("x") as f:json.dump(report,f,indent=2)
if findings or oversized:
 print(json.dumps(report,indent=2));raise SystemExit(2)
(d/"source_paths_final.nul").write_bytes(b"\0".join(p.encode() for p in selected)+b"\0")
print(json.dumps(report,indent=2))
