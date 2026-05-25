import os

ext = ('.h', '.cpp', '.xml', '.yaml', '.launch', '.sh', '.txt', '.py', '.md')
root = r'C:\Users\Administrator\Desktop\tokens\baxter-pnp-master\baxter-pnp-master'

results = []
for r, dirs, fs in os.walk(root):
    for f in fs:
        if f.endswith(ext) and r != root:
            results.append((os.path.join(r, f), sum(1 for _ in open(os.path.join(r, f)))))

results.sort(key=lambda x: -x[1])

# Split
drgs_only = [(p, l) for p, l in results if 'hardware' not in p and 'utils' not in p and 'tasks' not in p and '.py' not in p]
orig = [(p, l) for p, l in results if 'hardware' in p or 'utils' in p or 'tasks' in p]

# Categorize DRGS
cats = {
    'include/*.h (接口/头文件)': [],
    'src/*.cpp (实现代码)': [],
    'tests/*.cpp (测试代码)': [],
    'docs/*.md (设计文档)': [],
    'CMake/XML/YAML/launch': [],
    'scripts/bt/nodes 等': [],
}

for p, l in drgs_only:
    bn = os.path.basename(p)
    dn = os.path.basename(os.path.dirname(p))
    if 'include' in p and '.h' in p:
        cats['include/*.h (接口/头文件)'].append((p, l))
    elif 'tests' in p or 'test' in bn:
        cats['tests/*.cpp (测试代码)'].append((p, l))
    elif 'docs' in p and '.md' in p:
        cats['docs/*.md (设计文档)'].append((p, l))
    elif 'src' in p and '.cpp' in p:
        cats['src/*.cpp (实现代码)'].append((p, l))
    elif 'CMakeLists' in p or '.xml' in p or '.yaml' in p or '.launch' in p or 'package' in p:
        cats['CMake/XML/YAML/launch'].append((p, l))
    else:
        cats['scripts/bt/nodes 等'].append((p, l))

print('=' * 65)
print('  DRGS 项目代码统计')
print('=' * 65)

for cat, files in cats.items():
    total = sum(l for _, l in files)
    print(f'\n  [{cat}]  {total} 行')
    for p, l in files:
        print(f'    {l:>5}  {os.path.basename(os.path.dirname(p))}/{os.path.basename(p)}')
    print(f'    {"─" * 30}')
    print(f'    小计: {total} 行, {len(files)} 文件')

print(f'\n\n  [原始 baxter-pnp (保留未改)]')
for p, l in orig:
    print(f'    {l:>5}  {os.path.basename(os.path.dirname(p))}/{os.path.basename(p)}')
print(f'    小计: {sum(l for _,l in orig)} 行, {len(orig)} 文件')

# Grand total
drgs_total = sum(l for _, l in drgs_only)
orig_total = sum(l for _, l in orig)
total = drgs_total + orig_total

print()
print('┌─────────────────────────────────────────────────────┐')
print(f'│  DRGS 新增代码(含设计文档):  {drgs_total:>5} 行 ({len(drgs_only):>2} 文件) │')
print(f'│  DRGS 新增代码(不含 .md):    {drgs_total - sum(l for _,l in drgs_only if ".md" in p):>5} 行 │')
print(f'│  原始 baxter-pnp(保留):      {orig_total:>5} 行 ({len(orig):>2} 文件) │')
print(f'│  ─────────────────────────────────────────────   │')
print(f'│  总计:                      {total:>5} 行 ({len(results):>2} 文件) │')
print('└─────────────────────────────────────────────────────┘')
