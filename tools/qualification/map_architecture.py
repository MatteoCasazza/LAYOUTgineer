"""Static source dependency map; no repository modules or runners imported."""
import argparse
import ast
import hashlib
import importlib.util
import json
from pathlib import Path

ROOT=Path(__file__).resolve().parents[2]


def components(graph):
    index={};low={};stack=[];active=set();result=[]
    def visit(node):
        index[node]=low[node]=len(index);stack.append(node);active.add(node)
        for other in graph.get(node,()):
            if other not in index:visit(other);low[node]=min(low[node],low[other])
            elif other in active:low[node]=min(low[node],index[other])
        if low[node]==index[node]:
            group=[]
            while True:
                value=stack.pop();active.remove(value);group.append(value)
                if value==node:break
            if len(group)>1 or node in graph.get(node,()):result.append(sorted(group))
    for node in sorted(graph):
        if node not in index:visit(node)
    return sorted(result)


def map_sources(root=ROOT):
    modules={}
    for path in sorted((root/'src/thesis').rglob('*.py')):
        name='.'.join(path.relative_to(root/'src').with_suffix('').parts)
        if name.endswith('.__init__'):name=name[:-9]
        modules[name]=path
    edges=[];dynamic=[];files=[]
    for module,path in modules.items():
        raw=path.read_bytes();tree=ast.parse(raw.decode('utf-8-sig'))
        files.append(dict(module=module,path=path.relative_to(root).as_posix(),sha256=hashlib.sha256(raw).hexdigest()))
        package=module if path.name=='__init__.py' else module.rpartition('.')[0]
        class Visitor(ast.NodeVisitor):
            depth=0
            def visit_FunctionDef(self,node):
                self.depth+=1;self.generic_visit(node);self.depth-=1
            visit_AsyncFunctionDef=visit_FunctionDef
            def visit_Import(self,node):
                for name in node.names:
                    if name.name in modules:edges.append(dict(source=module,target=name.name,line=node.lineno,lazy=bool(self.depth)))
            def visit_ImportFrom(self,node):
                base=importlib.util.resolve_name('.'*node.level+(node.module or ''),package) if node.level else node.module or ''
                for alias in node.names:
                    target=base+'.'+alias.name
                    if target not in modules:target=base
                    if target in modules:edges.append(dict(source=module,target=target,line=node.lineno,lazy=bool(self.depth)))
            def visit_Call(self,node):
                name=ast.unparse(node.func)
                if any(key in name for key in ('import_module','spec_from_file_location','_private','load_private')):
                    dynamic.append(dict(module=module,line=node.lineno,call=name,args=[ast.unparse(a) for a in node.args[:2]],lazy=bool(self.depth)))
                if name.endswith('import_module') and node.args and isinstance(node.args[0],ast.Constant) and node.args[0].value in modules:
                    edges.append(dict(source=module,target=node.args[0].value,line=node.lineno,lazy=bool(self.depth),resolution='literal_dynamic'))
                self.generic_visit(node)
        Visitor().visit(tree)
    graphs=[]
    for top_only in [True,False]:
        graph={m:set() for m in modules}
        for edge in edges:
            if not top_only or not edge['lazy']:graph[edge['source']].add(edge['target'])
        graphs.append(components(graph))
    return dict(scope='Static import syntax, not dynamic runtime closure or proof that a cycle fails at import.',
                files=files,edges=edges,dynamic_loads=dynamic,top_level_components=graphs[0],all_import_components=graphs[1])


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--output',type=Path,required=True);args=parser.parse_args()
    output=args.output.resolve()
    if not output.is_relative_to(ROOT/'outputs/phase4d'):parser.error('Use a NEW Phase4D output directory')
    output.mkdir(parents=True,exist_ok=False);result=map_sources()
    (output/'dependencies.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
    print(json.dumps({key:len(result[key]) for key in ['files','edges','dynamic_loads','top_level_components','all_import_components']}))


if __name__=='__main__':main()
