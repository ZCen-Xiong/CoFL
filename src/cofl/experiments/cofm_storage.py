"""Project storage accounting: allocated/apparent inode union, 100GB hard limit.

Read-only. Shared runtime caches are counted but never deleted here. Callers
reserve output growth independently. Short-lived caching avoids scanning the
whole dataset for each control tick; force refresh before launching a stage.
"""
from pathlib import Path
import argparse,json,os,stat,time,copy

LIMIT_BYTES=100_000_000_000
_CACHE={}

def runtime_roots(repo):
    repo=Path(repo).resolve();home=Path.home()
    roots=[repo/p for p in ['artifacts/cof-m','.venv','.habitat','src','docs','reproduce','.pytest_cache']]
    roots.extend(home/p for p in ['.nv/ComputeCache','.cache/wandb','.cache/matplotlib','.cache/torch','.cache/uv'])
    python=(repo/'.venv/bin/python').resolve()
    if python.exists() and '.local/share/uv/python/' in str(python):roots.append(python.parent.parent)
    roots.extend(sorted(Path('/tmp').glob('cofm*')));roots.append(Path('/tmp/pytest-of-kuma'))
    return roots

def measure_storage(repo,*,extra_roots=(),refresh=False,max_age_s=5.,roots=None):
    """Return max(apparent, allocated) bytes across unique inodes.

    Explicit roots allow small independent tests. Directory symlinks are not
    traversed; the external Python installation is included explicitly.
    """
    paths=list(runtime_roots(repo) if roots is None else roots)+[Path(p) for p in extra_roots]
    paths=list(dict.fromkeys(str(Path(p).absolute()) for p in paths))
    key=tuple(paths);now=time.monotonic();cached=_CACHE.get(key)
    if cached and not refresh and now-cached[0]<=max_age_s:return dict(copy.deepcopy(cached[1]),cache_age_s=now-cached[0])
    seen=set();rows=[];issues=[];apparent=allocated=0
    for name in paths:
        path=Path(name)
        if not path.exists() and not path.is_symlink():continue
        stack=[path];a=b=n=0
        while stack:
            p=stack.pop()
            try:
                s=p.lstat();ident=(s.st_dev,s.st_ino);n+=1
                if ident in seen:continue
                seen.add(ident);a+=s.st_size;b+=s.st_blocks*512
                if stat.S_ISDIR(s.st_mode):stack.extend(p.iterdir())
            except FileNotFoundError:continue # atomic checkpoint replacement
            except OSError as error:issues.append(dict(path=str(p),error=repr(error)))
        apparent+=a;allocated+=b;rows.append(dict(path=name,entries=n,apparent_bytes=a,allocated_bytes=b))
    # A failed scan must not permit a low-space job to start.
    charged=max(apparent,allocated) if not issues else LIMIT_BYTES+1
    result=dict(bytes=charged,apparent_bytes=apparent,allocated_bytes=allocated,limit_bytes=LIMIT_BYTES,
        under_limit=not issues and charged<=LIMIT_BYTES,components={x['path']:max(x['apparent_bytes'],x['allocated_bytes']) for x in rows},
        roots=rows,issues=issues,scope='Unique inode union of CoF-M assets/env/source/tests plus declared shared runtime caches and external Python; max(actual allocated, apparent bytes)',
        cache_age_s=0.,scan_s=time.monotonic()-now,measured_at_unix_s=time.time(),
        excluded_shared_caches=['pip HTTP cache and unrelated HuggingFace models: unused by numeric-goal DFormer pipeline'])
    _CACHE[key]=(time.monotonic(),copy.deepcopy(result));return result

# Compatibility name for source coordinators.
capacity=measure_storage

def require_headroom(repo,*,reserve_bytes=2_000_000_000,extra_roots=()):
    result=measure_storage(repo,extra_roots=extra_roots,refresh=True)
    if result['bytes']+reserve_bytes>LIMIT_BYTES:raise RuntimeError('100GB actual-storage reserve exhausted; preserve valid data/models')
    return result

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--repo',type=Path,default=Path.cwd());p.add_argument('--output',type=Path);a=p.parse_args()
    result=measure_storage(a.repo,refresh=True)
    if a.output:
        with a.output.open('x') as f:json.dump(result,f,indent=2);f.write('\n')
    print(json.dumps(result,indent=2))
if __name__=='__main__':main()
