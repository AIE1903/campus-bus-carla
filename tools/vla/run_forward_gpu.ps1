$PY = "C:\vla\env310\Scripts\python.exe"
& tar.exe -xzf C:\vla\vla-tools.tgz -C C:\vla
$sp = (& $PY -c "import mmcv,os;print(os.path.dirname(os.path.dirname(mmcv.__file__)))").Trim()
$tfd = (& $PY -c "from pathlib import Path; import transformers; print(Path(transformers.__file__).parent)").Trim()
Copy-Item -Recurse -Force "C:\vla\unidrivevla\qwenvl3\transformers_replace\models\*" "$tfd\models\" -ErrorAction SilentlyContinue
# config 必须是 True（走 DAF = 我们自实现的纯 torch kernel）。
# 注意：PS 5.1 的 `Set-Content -Encoding UTF8` 会写 BOM，Python 读 config 会报
# "invalid non-printable character U+FEFF"，所以用 .NET 显式无 BOM 写回。
$cfg = "C:\vla\unidrivevla\Bench2Drive\projects\configs\unidrivevla_b2d_stage2_unified_2b.py"
$txt = [IO.File]::ReadAllText($cfg)
$txt = $txt.TrimStart([char]0xFEFF) -replace "use_deformable_func = False", "use_deformable_func = True"
[IO.File]::WriteAllText($cfg, $txt, (New-Object System.Text.UTF8Encoding($false)))
& $PY C:\vla\apply_patches.py --repo C:\vla\unidrivevla --mmcv-dir $sp *>> C:\vla\forward_gpu.log
& $PY C:\vla\probe_forward.py --repo C:\vla\unidrivevla --vlm C:\vla\models\Qwen3-VL-2B-Instruct --device cuda --steps 3 *>> C:\vla\forward_gpu.log
