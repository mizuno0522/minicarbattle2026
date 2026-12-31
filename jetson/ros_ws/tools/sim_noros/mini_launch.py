"""launch ファイルを ROS なしで読み、起動するはずのノードと、渡るパラメータの一覧を返す"""
import os
import runpy

import yaml

from mini_ros import _mod

CFG = {}


class CTX:
    launch_configurations = CFG

    @staticmethod
    def perform_substitution(v):
        return res(v)


class LC:
    def __init__(self, n, default=None): self.n = n


class PE:
    def __init__(self, x): self.x = x if isinstance(x, list) else [x]


class PJ:
    def __init__(self, x): self.x = x


class PV:
    def __init__(self, v, value_type=None): self.v, self.t = v, value_type


class Decl:
    def __init__(self, n, default_value=None, **k): self.n, self.d = n, default_value


class Any:
    def __init__(self, *a, **k): self.a, self.k = a, k


class Node(Any): pass
class Inc(Any): pass
class Proc(Any): pass


class Op:
    def __init__(self, function=None, condition=None, **k): self.f, self.k = function, {'condition': condition}


class LD:
    def __init__(self, e=()): self.e = list(e)


class Cond:
    def __init__(self, x, neg=False): self.x, self.neg = x, neg
    def ok(self): return (res(self.x).strip().lower() in ('true', '1')) != self.neg


def res(v):
    if isinstance(v, LC): return CFG[v.n]
    if isinstance(v, PE): return str(eval(''.join(res(q) for q in v.x)))
    if isinstance(v, PJ): return os.path.join(*[res(q) for q in v.x])
    if isinstance(v, (list, tuple)): return ''.join(res(q) for q in v)
    if hasattr(v, 'perform'): return str(v.perform(CTX))
    return str(v)


def param(v):
    if isinstance(v, PV):
        s = res(v.v)
        return s if v.t is str else s.lower() in ('true', '1') if v.t is bool else v.t(s) if v.t else yaml.safe_load(s)
    if isinstance(v, (LC, PE, PJ)):
        q = yaml.safe_load(res(v))
        return '' if q is None else q
    return v


def install():
    _mod('launch', LaunchDescription=LD)
    _mod('launch.actions', DeclareLaunchArgument=Decl, IncludeLaunchDescription=Inc, OpaqueFunction=Op, ExecuteProcess=Proc, TimerAction=Any,
         SetEnvironmentVariable=Any, LogInfo=Any)
    _mod('launch.conditions', IfCondition=Cond, UnlessCondition=lambda x: Cond(x, True))
    _mod('launch.launch_description_sources', PythonLaunchDescriptionSource=Any)
    _mod('launch.substitutions', LaunchConfiguration=LC, PythonExpression=PE, PathJoinSubstitution=PJ)
    _mod('launch.substitution', Substitution=type('Substitution', (), {}))
    _mod('launch_ros')
    _mod('launch_ros.actions', Node=Node)
    _mod('launch_ros.parameter_descriptions', ParameterValue=PV)


def _walk(path, args, out):
    old = dict(CFG)
    CFG.update(args)

    def go(es):
        for x in es or []:
            if isinstance(x, Decl):
                if x.n not in CFG:
                    CFG[x.n] = res(x.d)
                continue
            c = getattr(x, 'k', {}).get('condition')
            if c is not None and not c.ok():
                continue
            if isinstance(x, Op):
                go(x.f(CTX))
            elif isinstance(x, Inc):
                _walk(res(x.a[0].a[0]), {k: res(v) for k, v in x.k.get('launch_arguments', ())}, out)
            elif isinstance(x, Node):
                name, p = res(x.k.get('name') or x.k['executable']), {}
                for q in x.k.get('parameters', []):
                    if isinstance(q, dict):
                        p.update({k: param(v) for k, v in q.items()})
                        continue
                    with open(res(q), encoding='utf-8') as f:
                        d = yaml.safe_load(f) or {}
                    for key in ('/**', name, '/' + name):
                        p.update((d.get(key) or {}).get('ros__parameters') or {})
                out.append(dict(package=x.k['package'], exe=res(x.k['executable']), name=name, params=p,
                                remap={res(a): res(b) for a, b in x.k.get('remappings', [])}))
    go(runpy.run_path(path)['generate_launch_description']().e)
    CFG.clear()
    CFG.update(old)


def load(path, args):
    """知らない引数は間違いとして止める (ros2 launch は黙って無視するので、書き間違いに気付けない)"""
    top = [x.n for x in runpy.run_path(path)['generate_launch_description']().e if isinstance(x, Decl)]
    bad = [k for k in args if k not in top]
    if bad:
        raise SystemExit(f'{os.path.basename(path)} に無い引数: {bad}')
    CFG.clear()
    out = []
    _walk(path, args, out)
    return out
