# campus-bus-carla 鈥?鏍″反鑷姩椹鹃┒锛欳ARLA + VLA

鍦ㄧ湡鏈轰箣鍓嶏紝鍏堝湪涓€涓?*鐪熷疄鐨勬牎鍥満鏅?*閲屾妸銆岀浉鏈?鈫?鎰熺煡 鈫?鍐崇瓥 鈫?鎺у埗銆嶉棴鐜窇閫氥€?
- **鍦板浘**锛氭妸瀛︽牎鐨?LG600 涓夌淮妯″瀷锛坓lb锛夊鍏?CARLA 婧愮爜鐗堬紝鐢熸垚鍙姞杞姐€佸彲琛岄┒鐨勮嚜瀹氫箟鍦板浘
- **杞﹁締**锛欳ARLA 鑷甫閲嶅瀷鍗¤溅 `european_hgv` 褰撴牎宸存浛韬紙CARLA 0.9.16 娌℃湁 bus 钃濆浘锛?- **鎰熺煡**锛歒OLO 妫€娴?+ 鍗曠洰鍦伴潰鍋囪娴嬭窛锛?*鍙湅鍥惧儚锛屼笉璇荤湡鍊?*
- **鍐崇瓥**锛氬浐瀹氳鍒欙紙杩欐槸鐣欑粰 VLA 鐨勪綅缃級
- **璇勪及**锛氫簲绫绘寚鏍囷紝鍙ｅ緞瀵归綈璇剧▼ proposal 搂4.2

> 鏈粨搴撶殑绗竴鐩爣鏄€屾妸闂幆璺戦€氥€嶏紝涓嶆槸銆屾妸妯″瀷璋冨ソ銆嶃€傞粯璁ら€傞厤鍣?`yolo_rule`
> 鏄竴鐗堣兘鐪熷疄宸ヤ綔鐨勫熀绾匡紱鎹?VLA 鍙敼涓€琛?`--adapter`銆?
---

## 蹇€熷紑濮?
### 1. 鐜

CARLA 瀹樻柟鍙敮鎸?**Python 3.7鈥?.12**锛屼笖 **Python 鐗堟湰蹇呴』鍜?CARLA 棰勭紪璇戠殑瀹㈡埛绔?wheel 涓€鑷?*锛堟垜浠槸 3.11锛夛細

```powershell
conda create -n carla-vla python=3.11 -y
conda activate carla-vla

# RTX 5060 鏄?Blackwell(sm_120)锛屽繀椤?cu128锛屽惁鍒?CUDA 鍔犺浇涓嶄簡
pip install torch torchvision --index-url https://download.pytorch.org/whl/cu128
pip install -r requirements.txt
pip install carla==0.9.16        # 鐗堟湰蹇呴』鍜屾湇鍔″櫒涓€鑷?```

### 2. 鍦板浘

**瀵煎叆**鑷畾涔夊湴鍥惧繀椤绘湁 **CARLA 婧愮爜鐗?*锛堟墦鍖呯増娌℃湁 Unreal 缂栬緫鍣級銆?瀹屾暣娴佺▼鍜岃俯杩囩殑鍧戣 [`docs/campus-import-report.md`](docs/campus-import-report.md)锛?鏈€鐭搷浣滆矾寰勮 [`maps/README.md`](maps/README.md)銆?
宸茬粡缂栬瘧濂界殑璇濓紝鐩存帴鐢ㄦ垜浠鍑虹殑鍦板浘鍚姩锛堢潃鑹插櫒缂撳瓨杩囧悗绾?60 绉掞級锛?
```powershell
& "D:\UE4\Engine\Binaries\Win64\UE4Editor.exe" `
    "D:\carla\Unreal\CarlaUE4\CarlaUE4.uproject" `
    "/Game/map_package/Maps/LG600/LG600" `
    -game -carla-server -windowed -ResX=960 -ResY=540 -quality-level=Low
```

#### 娌℃湁杩欏紶鍥炬€庝箞鍔?
**鍙窇绠楁硶鐨勮瘽涓嶉渶瑕佹牎鍥浘**锛岀敤瀹樻柟鍦板浘涓€鏍疯兘娴嬪叏閮ㄤ簲绫绘寚鏍囷細

```powershell
python scripts/run_demo.py --town Town10HD_Opt --scenario free_drive --adapter yolo_rule
```

#### 鏍″洯鍥炬€庝箞缁欓槦鍙嬶紙宸查獙璇侊細**鍙紶 221 MB**锛?
**缁撹锛氶槦鍙嬬敤瀹樻柟 CARLA 0.9.16 + 鎴戜滑杩欎唤 221 MB 鐨勫湴鍥惧氨澶熶簡锛屼笉鐢ㄤ紶鍗佸嚑 GB銆?*

璇佹嵁锛歚runs/campus_map/official_final_verified.png` 鈥斺€?閭ｆ槸**瀹樻柟 0.9.16 鎵撳寘鐗?*
鐨勭獥鍙ｆ埅鍥撅紝璺戠殑灏辨槸鎴戜滑鐨勬牎鍥浘銆俙official_with_our_cooked_town.png` 鏄厤濂楃殑
瀵圭収瀹為獙锛堟妸鎴戜滑 cook 鐨?Town10HD_Opt 瑕嗙洊杩涘畼鏂瑰寘锛屼篃鑳芥甯告覆鏌擄級銆?
闃熷弸闇€瑕佺殑涓滆タ锛?
| 椤?| 鏉ユ簮 | 澶у皬 |
|---|---|---|
| CARLA 0.9.16 鎵撳寘鐗?| 瀹樻柟涓嬭浇锛堟湰鏉ュ氨瑕佷笅锛?| 18 GB |
| cooked 鐨?`map_package/` | 鎴戜滑鎻愪緵 | **221 MB** |
| `maps/LG600.xodr` | 鏈粨搴?| 1.8 KB |

**宸查獙璇佸埌浠€涔堢▼搴?*锛?026-11-24锛岀敤鐨勬槸瀹樻柟閭ｄ竴濂楋紝涓嶆槸鎴戜滑鐨勬簮鐮佺幆澧冿級锛?
| 楠岃瘉椤?| 缁撴灉 | 璇佹嵁 |
|---|---|---|
| 瀹樻柟 0.9.16 鍔犺浇鍦板浘骞舵覆鏌?| 鉁?| `runs/campus_map/official_final_verified.png` |
| 瀹樻柟瀹㈡埛绔繛瀹樻柟鏈嶅姟绔鍒板湴鍥?| 鉁?`map_package/Maps/LG600/LG600`锛寈odr 1893 瀛楄妭 | 瑙佷笅 |
| 鐢熸垚杞﹁締骞惰椹?| 鉁?`vehicle.audi.a2`锛?.11 m/s | `official_client_check.png` |
| 杞︿笂鐩告満鍑哄浘 | 鉁?鐢婚潰鏄牎鍥亾璺?| `runs/campus_map/official_client_check.png` |
| **鏈」鐩殑 YOLO 闂幆璺戝湪瀹樻柟鍖呬笂** | 鈿狅笍 **鏈獙璇?* | 闇€瑕佸湪 3.12 鐜閲嶈 torch/ultralytics |

鏈€鍚庝竴椤规病鍋氱殑鍘熷洜锛氭垜浠殑瀹㈡埛绔槸婧愮爜鐗?`33441fe`锛屽拰瀹樻柟 `0.9.16` 鐨?RPC 涓嶅吋瀹癸紝
蹇呴』鐢ㄥ畼鏂?wheel锛圥ython **3.12**锛夋墠琛屻€傚湴鍥句笌浼犳劅鍣ㄩ摼璺凡缁忛獙璇侀€氫簡锛?鍓╀笅鐨?YOLO 閮ㄥ垎涓庡湴鍥炬棤鍏筹紝浣嗙‘瀹炶繕娌″湪瀹樻柟鐜閲岃窇杩囦竴閬嶃€?
鈿狅笍 **Windows 涓婁笉瑕佺敤 `pip install carla==0.9.16`**锛圥yPI 涓婃湭蹇呮湁 Windows 杞瓙锛夈€?鐢ㄥ畼鏂瑰彂琛屽寘閲岃嚜甯︾殑閭ｄ釜 wheel锛屼笖蹇呴』鏄?**Python 3.12**锛?
```powershell
# 瀹樻柟鍖呴噷鐨勬枃浠讹細PythonAPI\carla\dist\carla-0.9.16-cp312-cp312-win_amd64.whl
py -3.12 -m venv D:\carla\env312
D:\carla\env312\Scripts\python.exe -m pip install `
    "<CARLA_ROOT>\PythonAPI\carla\dist\carla-0.9.16-cp312-cp312-win_amd64.whl"
```

瑁呭ソ鍦板浘鍚庯紝鐩存帴鐢ㄥ畼鏂瑰鎴风楠岃瘉锛?
```powershell
D:\carla\env312\Scripts\python.exe scripts\verify_with_official_client.py
```

涓€鏉″懡浠よ濂斤紙鎷峰湴鍥俱€佹嫹 xodr銆佹敼榛樿鍥撅級锛?
```powershell
python scripts/install_campus_map.py --carla-root "D:\CARLA_0.9.16"
```

鐒跺悗鐩存帴鍚姩 `CarlaUE4-Win64-Shipping.exe`锛岃捣鏉ュ氨鏄牎鍥浘銆?
##### 涓轰粈涔堝繀椤绘敼榛樿鍥?
**鎵撳寘鐗堜笉璁ゅ懡浠よ鎸囧畾鐨勮嚜瀹氫箟鍦板浘銆?* 瀹炴祴
`CarlaUE4-Win64-Shipping.exe /Game/map_package/Maps/LG600/LG600`
浼氶潤榛樺洖閫€鍒?`GameDefaultMap`锛圱own10HD锛夛紱浣嗗悓鏍锋柟寮忎紶鑷甫鐨?`/Game/Carla/Maps/Town05` 鍗磋兘鍔犺浇銆?
鎵€浠ュ鑷畾涔夊湴鍥撅紝闈犺氨鐨勫姙娉曟槸鐩存帴鎶?`Config/DefaultEngine.ini` 閲?`GameDefaultMap` / `ServerDefaultMap` / `EditorStartupMap` 鏀规垚鎴戜滑鐨勫湴鍥?锛堣剼鏈細鑷姩鏀瑰苟澶囦唤鍘熸枃浠讹級銆傚彟涓€鏉¤矾鏄敤**鐗堟湰鍖归厤**鐨?Python 瀹㈡埛绔皟
`client.load_world('LG600')`銆?
##### 涓や釜蹇呴』鐭ラ亾鐨勫潙

1. **`.xodr` 涓嶆槸 UE 璧勬簮锛宑ook 鍜?stage 閮戒笉浼氬甫瀹冦€?*
   灏戣瀹冪殑鐥囩姸寰堝鏄撹鍒わ細鍦板浘鏂囦欢閮藉湪銆乣get_available_maps()` 涔熻兘鍒楀嚭 `LG600`锛?   浣嗕竴鍔犺浇灏辨姤 `unable to parse the OpenDRIVE XML string`锛岀劧鍚庡洖閫€榛樿鍥俱€?2. **鍛戒护琛屼紶鍦板浘鍙傛暟瀵硅嚜瀹氫箟鍦板浘鏃犳晥**锛堣涓婏級銆?
> 鏃╁厛鎴戜竴搴︿互涓烘槸銆宑ooked 璧勬簮鏍煎紡涓嶅吋瀹广€嶏紝閭ｆ槸閿欑殑鈥斺€旀妸鎴戜滑鐨?> `Town10HD_Opt` 瑕嗙洊杩涘畼鏂瑰寘鍚屾牱鑳借窇锛岃鏄庤祫婧愭牸寮忔槸閫氱殑锛岄棶棰樺彧鍦ㄥ姞杞芥柟寮忋€?
##### 濡傛灉瑕佽嚜宸辨墦鐙珛鍖咃紙鍙€夛級

涓嶉渶瑕佸畼鏂瑰寘銆佹兂杩炲紩鎿庝竴璧峰彂锛屽彲浠?`make package` 鎵撲竴涓拰瀹樻柟涓嬭浇鍖呭悓绫荤殑鐙珛鐩綍锛?
```powershell
D:\carla\_build.bat package        # 鍐呴儴璋?Util\BuildTools\Package.bat
```

浜х墿 `D:\carla\Build\UE4Carla\<version>\WindowsNoEditor\`锛屽甫 `CarlaUE4.exe`锛?**涓嶉渶瑕?UE4銆佷笉闇€瑕佹簮鐮?*銆?
| 鐗堟湰 | 浣撶Н | 璇存槑 |
|---|---|---|
| 瀹屾暣鍖咃紙cook 鍏ㄩ儴 Town 鍦板浘锛?| 18.36 GB | 澶囦唤鍦?`33441fe-FULL-backup` |
| 鐦﹁韩鍖咃紙鍙?cook 鏍″洯鍥撅級 | 13.44 GB | `33441fe-dirty` |

鐦﹁韩鍋氭硶锛歚DefaultGame.ini` 閲屾妸 Town01鈥揟own10HD 鐨?`MapsToCook` 娉ㄩ噴鎺夛紝鍙暀鎴戜滑杩欏紶锛?`DefaultEngine.ini` 鐨?`GameDefaultMap` 鏀规垚鏍″洯鍥俱€俢ook 鍖呮暟 13774 鈫?4653銆?
鈿狅笍 鎵撳寘涓変釜鍧戯細

1. **浠撳簱娌℃湁 git tag** 鈫?`Package.bat` 鍙栦笉鍒扮増鏈彿鐩存帴閫€鍑猴紙宸插姞鍏滃簳鐗堟湰鍙凤級銆?2. **32 涓苟琛岀紪璇戞墦鐖?15.3 GB 鍐呭瓨**锛坄C3859`/`C1076`锛夈€傚凡鍐?   `D:\UE4\Engine\Saved\UnrealBuildTool\BuildConfiguration.xml` 闄愬埗 `MaxParallelActions=8`銆?3. **鎵撳寘鏃剁殑 cook 浼氭竻绌?`Saved/Cooked`**锛屼箣鍓嶅崟鐙?cook 鐨勪骇鐗╀細琚啿鎺夈€?
### 3. 璺戜竴娆￠棴鐜?
```powershell
python scripts/run_demo.py --scenario straight_static --adapter yolo_rule --duration 40
```

`--town` 涓嶄紶鏃剁敤鏈嶅姟绔綋鍓嶅凡鍔犺浇鐨勫湴鍥撅紙鑷畾涔夊湴鍥惧繀椤昏繖鏍凤級銆?
### 4. 鐪嬬粨鏋?
```powershell
python scripts/run_eval.py runs/<run_id>          # 鎸囨爣 + 鍦烘櫙鏈熸湜鏍￠獙
python scripts/summarize_run.py runs/<run_id>     # 閫愬抚鏃堕棿绾?python scripts/annotate_run.py runs/<run_id>      # 鍦ㄥ綍濂界殑鍥句笂閲嶇敾妫€娴嬫
```

浜х墿鍦?`runs/<run_id>/`锛歚frames.jsonl`锛堥€愬抚鐪熷€?+ 鎰熺煡 + 鍔ㄤ綔锛夈€乣images/`锛圝PEG锛夈€?`meta.json`銆乣summary.json`銆?
---

## 缁撴瀯

```
scripts/run_demo.py              鍏ュ彛
  鈹?  鈹溾攢鈹€ campus_vla/sim/            浠跨湡灞傦紙CARLA 鐩稿叧鐨勪竴鍒囷級
  鈹?    world.py      鍚屾涓栫晫 / 鑷溅 / 鐩告満 / 鐪熷€?  鈹?    scenario.py   璇?yaml銆佹憜鐩爣銆佽Е鍙戙€佸畬鎴愬垽瀹?  鈹?    traffic.py    Traffic Manager 鑳屾櫙杞︽祦
  鈹?  鈹溾攢鈹€ campus_vla/perception/     鎰熺煡灞傦紙鍍忕礌 鈫?绫筹級
  鈹?    yolo.py       妫€娴?鈫?Detection
  鈹?    camera.py     鍗曠洰鍦伴潰鍋囪娴嬭窛
  鈹?  鈹溾攢鈹€ campus_vla/vla/            鍐崇瓥灞傦紙瑙傛祴 鈫?鍔ㄤ綔锛?  鈹?    base.py       鈽?濂戠害锛歄bservation / Action / VLAAdapter
  鈹?    rule_yolo.py  鈽?鐜板湪鍦ㄧ敤鐨勯€傞厤鍣?  鈹?    rules.py      绾鍒欐帶鍒跺櫒锛堜笉渚濊禆鎰熺煡锛?  鈹?    mock.py       鍚冪湡鍊肩殑鍐掔儫閫傞厤鍣?  鈹?    registry.py   build("yolo_rule")
  鈹?  鈹溾攢鈹€ campus_vla/agent/loop.py   涓诲惊鐜細寮傛鎺ㄧ悊 + hold-last
  鈹?  鈹斺攢鈹€ campus_vla/                璁板綍涓庤瘎浼?        recorder.py   閫愬抚钀界洏
        metrics.py    浜旂被鎸囨爣锛堢函鍑芥暟锛屽彲鑴辨満閲嶇畻锛?        config.py     鎵€鏈夊彲璋冨弬鏁伴泦涓簬姝?```

### 涓€娆?tick 鐨勯『搴?
```
env.tick(action)
  鈫?搴旂敤鎺у埗銆亀orld.tick()銆佸彇鐩告満鍥俱€佺畻鐪熷€硷紙淇濋櫓鏉犫啋鐩爣琛ㄩ潰锛?runtime.update(now)
  鈫?琛屼汉璧板姩銆佽Е鍙戝垽瀹氥€佸畬鎴愬垽瀹?recorder.write(result, action)
  鈫?frames.jsonl + 姣?5 甯у瓨涓€寮犲浘
鑻ヤ笂涓€甯х殑鎺ㄧ悊鍥炴潵浜?鈫?鎹㈠姩浣滐紱娌″洖鏉?鈫?娌跨敤锛坔old-last锛?绌洪棽 鈫?鎶?Observation 涓㈢粰绾跨▼姹犺窇 adapter.act()
```

---

## 涓変釜鍏抽敭璁捐

**鈶?濂戠害鍏堣銆?* 涓婂眰鍙 `Observation` / `Action`锛屾ā鍨嬪師濮嬭緭鍑虹敱閫傞厤鍣ㄧ炕璇戙€?鎹㈡ā鍨?= 鏂板涓€涓€傞厤鍣ㄦ枃浠?+ 鏀逛竴琛?`--adapter`銆傜悊鐢辫
[`docs/vla-contract.md`](docs/vla-contract.md)銆?
**鈶?鐪熷€间笌鎰熺煡涓ユ牸鍒嗙銆?* `Observation.extra` 閲岀‘瀹炲甫鐪熷€硷紝浣?*鍙湁 `mock` 鍏佽璇?*
鈥斺€斿畠鏄獙璇佺绾块€氫笉閫氱殑鍐掔儫宸ュ叿銆俙rule_yolo` 鍙湅鍍忕礌銆傝褰曢噷
`perception_distance_m` 鍜?`truth_distance_m` 鏄袱涓瓧娈碉紝`data_src` 鏍囨槑杩欑粍鏁版槸涓嶆槸鐪熷€肩畻鐨勩€?
**鈶?寮傛鎺ㄧ悊 + hold-last銆?* 鎺у埗璺?20 Hz锛屼絾 YOLO 涓€娆?19鈥?42 ms銆傛帹鐞嗕笉闃诲寰幆锛?鍚屼竴鏃跺埢鏈€澶氫竴涓湪椋烇紝娌″洖鏉ュ氨娌跨敤涓婁竴娆＄殑鍔ㄤ綔銆備唬浠锋槸**鏈夋晥鎺у埗棰戠巼绾?5鈥? Hz**锛?杩欎釜鏁板瓧鍐欏湪鎸囨爣閲岋紙`held_frames`锛夛紝涓嶅亣瑁呮槸 20 Hz銆?
---

## 鍦烘櫙

`scenarios/*.yaml` 鏄函鏁版嵁锛屼笉鍚唬鐮併€傚姞涓€涓祴璇曞満鏅笉鐢ㄦ敼 Python锛?
| 鍦烘櫙 | 鑰冧粈涔?| 鏈熸湜 |
|---|---|---|
| `free_drive` | 绌鸿矾宸¤埅 120 m | 涓嶅仠杞︺€佷笉纰版挒銆佽窇瀹?|
| `straight_static` | 姝ｅ墠鏂归潤姝㈤殰纰?| 鍋滆溅闂撮殧 0鈥?0 m銆佹棤纰版挒 |
| `obstacle_off_lane` | 闅滅鍦ㄨ溅閬撳 | **涓嶅仠杞?*锛堣鍋?0 娆★級 |
| `pedestrian_crossing` | 琛屼汉妯┛ | 鍋滆溅璁╄銆佷笉纰版挒 |
| `dynamic_traffic` | TM 椹卞姩鐨?12 杈嗚儗鏅溅 | 涓嶇鎾炪€佽窇瀹?|
| `scan_matrix` | 閫熷害 脳 璺濈鍙傛暟鎵弿 | 鎵归噺瀹為獙 |

---

## 鎸囨爣锛坄metrics.py`锛?
绾嚱鏁帮紝涓嶇 IO銆佷笉渚濊禆 numpy/cv2/yaml锛屾墍浠ヨ兘鑴辨満閲嶇畻銆佽兘鍗曟祴銆?
| 鎸囨爣 | 鍙ｅ緞 |
|---|---|
| `stopping_clearance_m` | 鍓嶄繚闄╂潬涓偣 鈫?鏈€杩戠洰鏍?*琛ㄩ潰**锛堜笉鏄腑蹇冭窛锛?|
| `brake_latency_ms` | 鍗遍櫓鍑虹幇 鈫?涓嬭揪鍑忛€熸寚浠?|
| `brake_to_standstill_ms` | 涓嬭揪鎸囦护 鈫?鐪熸鍋滀綇 |
| `false_stop_count` | 鏃犵湡瀹炲嵄闄╃殑鍋滆溅娆℃暟 |
| `collision` | CARLA 纰版挒浜嬩欢锛堜笉鐢ㄨ窛绂婚槇鍊间唬鐞嗭級 |
| `first_detection_distance_m` | 鎰熺煡绗竴娆℃姤鍑虹洰鏍囨椂鐪熷€兼湁澶氳繙 |
| `perception_error_m_*` | 娴嬭窛鍋忓樊锛堟劅鐭?鈭?鐪熷€硷級 |
| `missed_hazard_frames` | 鐪熷€煎凡缁忓緢杩戙€佹劅鐭ュ嵈娌℃姤鐨勫抚鏁?|

---

## 瀹炴祴缁撴灉锛堟牎鍥浘 LG600锛宍straight_static`锛?
```
鍋滆溅闂撮殧   2.20 m        棣栨妫€娴? 32.95 m
鍒跺姩鍝嶅簲   0.0 ms        娴嬭窛鍋忓樊  0.89 m锛堟渶澶?1.92锛?鎸囦护鈫掑仠绋? 1500 ms       婕忔      11 甯?璇仠/纰版挒  0 / 鏃?       鍦烘櫙鏈熸湜  鍏ㄩ儴閫氳繃
```

| 鍦烘櫙 | 缁撴灉 |
|---|---|
| `free_drive` | 鉁?閫氳繃锛?20.2 m锛? 娆¤鍋滐級 |
| `straight_static` | 鉁?閫氳繃 |
| `obstacle_off_lane` | 鉁?閫氳繃锛?20.1 m锛屾纭拷鐣ラ亾澶栫洰鏍囷級 |
| `dynamic_traffic` | 鉁?閫氳繃锛?20.2 m锛?|
| `pedestrian_crossing` | 鈿狅笍 鏈€氳繃锛氳鍋?1 娆★紝棣栨妫€娴嬪亸鏅氾紙7.7 m锛?|

---

## 鐩告満鎬庝箞瑁呯殑

瑁呭湪杞﹂《鍓嶇紭銆岄澶淬€嶏紙鑷姩椹鹃┒婵€鍏夐浄杈剧殑甯歌浣嶇疆锛夛紝涓嶆槸鎸￠鐜荤拑涓儴銆?
| 鍙傛暟 | 鍊?| 涓轰粈涔?|
|---|---|---|
| 瀹夎浣嶇疆 | `roof`锛岃溅椤?+0.1 m锛岃窛杞﹀ご 0.1 m | 鎸￠鐜荤拑涓儴浼氭媿鍒伴洦鍒凤紱閫€鍚?1 m 浼氭媿鍒拌嚜宸辩殑杞﹂《 |
| 姘村钩 FOV | 110掳 | 90掳 鏃跺湴闈㈡渶杩戝彲瑙?4.66 m锛屽仠杞︾嚎鍦?6 m锛屼綑閲忓お灏?|
| 淇 | 鈭?9掳 | 澶╃┖鍗?28.6%锛堢洰鏍?25鈥?0%锛夛紝鍦伴潰鏈€杩戝彲瑙?2.24 m |

**鐩告満楂樺害蹇呴』浼犵粰鎰熺煡灞?*锛氬崟鐩祴璺?`d = f路H/(v_bottom 鈭?v_horizon)` 閲岀殑 `H`
灏辨槸瀹冿紝淇话杩樹細绉诲姩鍦板钩绾裤€傚彧鏀逛豢鐪熶晶涓嶆敼鎰熺煡锛岃窛绂讳細閿欏悓鏍风殑鍊嶆暟銆?
璋冨弬鐢?`scripts/camera_geometry.py` 绠楃洸鍖哄拰澶╃┖鍗犳瘮銆?
---

## 宸茬煡闄愬埗

- **CARLA 0.9.16 娌℃湁 bus 钃濆浘**锛氱敤 `european_hgv`锛?.94脳2.89脳3.46 m锛夊綋鏍″反鏇胯韩
- **杩戣窛绂荤洸鍖虹害 2.2 m**锛氱洰鏍囪创鍒拌溅澶村悗鐩告満浼氱湅涓嶈锛岄潬銆岃繎璺濈涓㈠け = 閿佹鍒跺姩銆嶅鐞?- **閿佹 10 绉掑悗浼氶噸鏂拌瘯鎺?*锛氱粰妯┛琛屼汉鍦烘櫙鐣欑殑鎭㈠閫氶亾锛涢潤鎬侀殰纰嶅満鏅細鍐嶅線鍓嶆尓
- **YOLO 鍙 COCO 80 绫?*锛氳揣鏌溿€佽矾闅滆涓嶅嚭鏉ワ紝鍦烘櫙閲岀殑闅滅鐗╁繀椤绘槸杞?琛屼汉/鑷杞?- **杩滆窛绂绘祴璺濅笉鍑?*锛氳宸殢璺濈澧為暱锛?5 m 鍐呭彲淇?- **璇箟鍒嗗壊涓嶅彲鐢?*锛氬鍏ョ殑缃戞牸鍏ㄩ儴褰掑湪 `Terrain` 涓€绫?- **琛屼汉 AI 瀵艰埅涓嶅彲鐢?*锛氱己 `FBX2OBJ.exe`锛宍controller.ai.walker` 鐢ㄤ笉浜?- **鎺ㄧ悊鍜?CARLA 鎶?GPU**锛? GB 鏄惧瓨鍙兘璺?CARLA + 灏忔ā鍨?
---

## 鐩綍

```
campus_vla/          浠ｇ爜锛堣涓婇潰銆岀粨鏋勩€嶏級
scenarios/           鍦烘櫙鍗宠€冨嵎
scripts/             run_demo / run_eval / summarize_run / annotate_run /
                     calibrate_camera / camera_geometry / 鍦板浘瀵煎叆宸ュ叿
docs/                campus-import-report.md锛堝湴鍥惧鍏ュ叏娴佺▼锛?                     vla-contract.md锛堜负浠€涔堣杩欏眰濂戠害锛?tests/               绾?Python 鍗曟祴锛屼笉闇€瑕?CARLA锛?8 涓級
maps/                LG600.xodr锛堣矾缃戯級+ LG600_environment.fbx锛堝嚑浣曟簮鏂囦欢锛?```

## 鎹竴涓?VLA

1. 鍦?`campus_vla/vla/` 涓嬫柊寤?`my_model.py`
2. 瀹炵幇 `VLAAdapter` 鐨勪笁涓垚鍛橈細`name` / `reset()` / `act(obs) -> Action`
3. 鐢?`@register("my_model")` 瑁呴グ
4. `--adapter my_model`

鍙傝€?`campus_vla/vla/mock.py`銆?
