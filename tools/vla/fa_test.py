import torch
from flash_attn import flash_attn_varlen_kvpacked_func
import flash_attn
print("flash_attn", flash_attn.__version__)

torch.manual_seed(0)
dev = "cuda"
# kvpacked: q (total_q, nh, hd), kv (total_k, 2, nh, hd)
T, nh, hd = 128, 4, 64
q = torch.randn(T, nh, hd, device=dev, dtype=torch.float16)
kv = torch.randn(T, 2, nh, hd, device=dev, dtype=torch.float16)
cu = torch.tensor([0, T], device=dev, dtype=torch.int32)
out = flash_attn_varlen_kvpacked_func(q, kv, cu, cu, T, T, dropout_p=0.0, causal=False)
torch.cuda.synchronize()
print("VARLEN OK", tuple(out.shape), out.dtype, "finite", bool(torch.isfinite(out).all()))
print("cap", torch.cuda.get_device_capability(0))
