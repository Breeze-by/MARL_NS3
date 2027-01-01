#!/bin/bash
# Run on the host. The ROS commands run inside the isolated Humble rootfs.
set -euo pipefail
cd "$(dirname "$0")"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
case "${1:-}" in
  build)
    ./ros.sh colcon build --symlink-install --base-paths src --packages-select rosorin_description
    /usr/bin/python3 drive/split_cad.py
    ./ros.sh ./model.sh
    ./ros.sh bash drive/build.sh
    ./ros.sh bash nav/control/anchor/build.sh
    ./ros.sh bash nav/control/approach/build.sh
    ./ros.sh bash nav/control/ms200_sector/build.sh
    ./ros.sh bash nav/pace/build.sh
    ./ros.sh bash nav/control/fresh/build.sh
    ./ros.sh python3 -m drive.parking drive/parking-build build
    ./ros.sh bash -ec 'cmake -S nav/control -B nav/control/build -DCMAKE_BUILD_TYPE=Release; cmake --build nav/control/build -j2'
    ;;
  model) ROSORIN_GUI=1 ./ros.sh bash view/show.sh ;;
  drive)
    ROS_DOMAIN_ID=72 GAZEBO_MASTER_URI=http://127.0.0.1:11472 ./ros.sh xvfb-run -a python3 -m drive.check
    ;;
  nav)
    ROSORIN_SIM_CONTROL=1 ROS_DOMAIN_ID=74 GAZEBO_MASTER_URI=http://127.0.0.1:11474 ./ros.sh xvfb-run -a nav/demo.sh true
    ;;
  sil-build)
    ./ros.sh bash -ec 'cd study/deploy05; cmake -S . -B build -DCMAKE_BUILD_TYPE=Release; cmake --build build -j1'
    ./ros.sh bash study/deploy05/perturb_build/build.sh
    ./ros.sh bash study/deploy05/dynamic_build/build.sh
    /usr/bin/python3 -B study/deploy05/build_radio.py
    /usr/bin/python3 -B study/deploy05/build_radio.py --compact
    /usr/bin/python3 -B study/deploy05/build_radio.py --buffered
    ;;
  joint)
    shift
    batch="accept$(date +%Y%m%d%H%M%S)"
    case "${1:-}" in
      clock) ;;
      ""|-h|--help) /usr/bin/python3 -B -m study.deploy06.run "$batch" --help; exit ;;
      *) set -- "$@" --integrated ;;
    esac
    code=0
    /usr/bin/python3 -B -m study.deploy06.run "$batch" "$@" || code=$?
    if [[ ! -f study/deploy06/$batch.exit && ! -f study/deploy06/$batch.csv ]]; then exit "$code"; fi
    ./ros.sh python3 -B -m study.deploy06.audit "$batch"
    if [[ $1 == matrix ]]; then /usr/bin/python3 -B study/deploy06/summary.py "$batch"; fi
    echo "study/deploy06/$batch-results.csv"
    exit "$code"
    ;;
  sil)
    shift
    slot="manual-$(date +%Y%m%d%H%M%S)-$$"
    code=0
    /usr/bin/python3 -B -m study.deploy05.run "$slot" 93 "$@" --sil --field || code=$?
    ./ros.sh python3 -B -m study.deploy05.validate_sil
    if [[ -f study/deploy05/$slot/coverage.json && -f study/deploy05/$slot/received.json ]]; then
      ./ros.sh python3 -B -m study.deploy05.save_map "$slot"
    fi
    echo "study/deploy05/$slot"
    exit "$code"
    ;;
  integrated)
    case "${2:-}" in
      x|z|w) ;;
      *) echo '请选择 x、z 或 w 以及物理、无线种子' >&2; exit 2 ;;
    esac
    variant=()
    case "${5:-}" in
      "") ;;
      refresh) variant=(--refresh) ;;
      local20) variant=(--refresh --local20) ;;
      *) echo '可选配置为 refresh 或 local20' >&2; exit 2 ;;
    esac
    job="manual-$2-$(date +%Y%m%d%H%M%S)-$$"
    ROSORIN_SIM_CONTROL=fresh ROSORIN_FLEET=1 ROSORIN_FLEET_STOP=1 ROS_DOMAIN_ID=93 GAZEBO_MASTER_URI=http://127.0.0.1:11593 \
      ./ros.sh xvfb-run -a python3 -B -m study.campaign03.integrated explore --map "$2" \
      --seed "${3:?请指定物理种子}" --wifi-seed "${4:?请指定无线种子}" \
      --rate 1 --wmm --budget 120 "${variant[@]}" --out "/media/study/campaign03/$job"
    ./ros.sh python3 -B -m study.campaign03.grade "$job"
    ;;
  encounter-early|encounter-confirm)
    method=observe
    if [[ $1 == encounter-confirm ]]; then method=confirm; fi
    slot="manual$(date +%Y%m%d%H%M%S)-$$"
    job="/media/study/meeting04/$slot"
    code=0
    ROSORIN_SIM_CONTROL=fresh ROSORIN_FLEET=1 ROSORIN_FLEET_STOP=1 ROS_DOMAIN_ID=93 GAZEBO_MASTER_URI=http://127.0.0.1:11593 \
      ./ros.sh xvfb-run -a python3 -B -m "study.meeting04.$method" --wmm --budget 200 \
      --seed "${2:-2026124102}" --wifi-seed "${3:-41001}" --out "$job" || code=$?
    echo "$code" >"study/meeting04/$slot.exit"
    ./ros.sh python3 -B -m study.meeting04.score "$slot"
    exit "$code"
    ;;
  encounter)
    job="/media/study/campaign03/meeting-$(date +%Y%m%d%H%M%S)-$$"
    ROSORIN_SIM_CONTROL=fresh ROSORIN_FLEET=1 ROSORIN_FLEET_STOP=1 ROS_DOMAIN_ID=93 GAZEBO_MASTER_URI=http://127.0.0.1:11593 \
      ./ros.sh xvfb-run -a python3 -B -m study.campaign03.challenge6 --wmm --budget 200 \
      --seed "${2:-2026124102}" --wifi-seed "${3:-41001}" --out "$job"
    ./ros.sh python3 -B -m study.campaign03.challenge --score --out "$job"
    ./ros.sh python3 -B -m nav.campaign_arrival "$job"
    ./ros.sh python3 -B -m study.campaign03.encounter_audit "$job"
    ;;
  fleet)
    case "${2:-}" in
      burst|isolate|explore|passage) ;;
      *) echo '请选择 burst、isolate、explore 或 passage' >&2; exit 2 ;;
    esac
    shift
    ROSORIN_SIM_CONTROL=1 ROS_DOMAIN_ID=80 GAZEBO_MASTER_URI=http://127.0.0.1:11480 \
      exec ./ros.sh xvfb-run -a python3 -m nav.fleet "$@"
    ;;
  qualify)
    if [[ ${5:-} == deploy ]]; then
      ROSORIN_SIM_CONTROL=fresh ROS_DOMAIN_ID=78 GAZEBO_MASTER_URI=http://127.0.0.1:11478 \
        exec ./ros.sh xvfb-run -a bash nav/qualify.sh "$2" "$3" "$4" anchor parking
    fi
    ROSORIN_SIM_CONTROL=${ROSORIN_SIM_CONTROL:-1} ROS_DOMAIN_ID=78 GAZEBO_MASTER_URI=http://127.0.0.1:11478 \
      exec ./ros.sh xvfb-run -a bash nav/qualify.sh "${2:-pillar}" "${3:-1}" "${4:-smac}"
    ;;
  guard)
    case "${2:-faults}" in
      faults) trial=(nav.guard_bench) ;;
      crossing) trial=(nav.guard_bench --cross) ;;
      heartbeat) trial=(nav.guard_nav) ;;
      meeting) trial=(nav.meeting --solver sor0.9) ;;
      low) trial=(nav.low_bench) ;;
      *) echo '请选择 faults、crossing、heartbeat、meeting 或 low' >&2; exit 2 ;;
    esac
    ROSORIN_SIM_CONTROL=1 ROS_DOMAIN_ID=79 GAZEBO_MASTER_URI=http://127.0.0.1:11479 \
      exec ./ros.sh xvfb-run -a python3 -m "${trial[@]}"
    ;;
  solo|deploy|team)
    map=${4:-x}
    if [[ $1 != team ]]; then map=${2:-x}; fi
    case "$map" in
      x) scene=x1f1a2; seed=1391281982; domain=75 ;;
      z) scene=z1f1a2; seed=431249825; domain=76 ;;
      w) scene=w1f1a2; seed=620293406; domain=77 ;;
      *) echo '地图请选择 x、z 或 w' >&2; exit 2 ;;
    esac
    if [[ $1 == deploy ]]; then
      pace=uniform
      case "${3:-1}" in 1|1.0) pace=sectors ;; esac
      ROSORIN_SIM_CONTROL=fresh ROS_DOMAIN_ID=$domain GAZEBO_MASTER_URI=http://127.0.0.1:114$domain \
        exec ./ros.sh xvfb-run -a bash nav/explore.sh "$scene" "$seed" "${3:-1}" deploy "${4:-120}" "$pace" parking
    fi
    if [[ $1 == solo ]]; then
      ROSORIN_SIM_CONTROL=1 ROS_DOMAIN_ID=$domain GAZEBO_MASTER_URI=http://127.0.0.1:114$domain \
        exec ./ros.sh xvfb-run -a bash nav/explore.sh "$scene" "$seed"
    fi
    task=${2:?请指定新的工单名，例如 tborin02}
    session=${3:?请指定新的会话号}
    args=(--task "$task" --arm good)
    /usr/bin/python3 -B team.py "${args[@]}" plan --case "$scene" "$seed" "$session" --reuse-build tbd2001
    /usr/bin/python3 -B team.py "${args[@]}" run --keep-raw
    /usr/bin/python3 -B view/replay.py "$task"
    ;;
  *)
    echo '在本机运行 ROSOrin 仿真'
    echo '  ./sim.sh model     用 RViz 查看模型与传感器坐标'
    echo '  ./sim.sh drive     检查麦轮、雷达、超时和停车锁存'
    echo '  ./sim.sh nav       在新目录中运行单车建图和绕柱导航'
    echo '  ./sim.sh solo [x|z|w]    单车自主探索并离线评价本地图'
    echo '  ./sim.sh deploy [x|z|w] [倍速] [秒数]    单车无真值终止试验，默认 1 倍、120 仿真秒'
    echo '  ./sim.sh qualify [场景] [倍速] [smac|navfn]    默认 pillar、1 倍、smac。smac 后加 deploy 测试驻车及 TF 修复'
    echo '  ./sim.sh guard [faults|crossing|heartbeat|meeting|low]    车端保护专项'
    echo '  ./sim.sh fleet [burst|isolate|passage|explore]    三车 ns-3 断链、单车失联、窄道及无真值终止专项'
    echo '  ./sim.sh encounter-early [物理种子] [无线种子]    V4 三车会车，实收路线提前让行'
    echo '  ./sim.sh encounter-confirm [物理种子] [无线种子]    提前让行并在连续派单前复核到位'
    echo '  ./sim.sh encounter [物理种子] [无线种子]    三车未知通道相向会车 B6'
    echo '  ./sim.sh sil x1|w1|z1 [nominal|mild|rough|combo|offset] [--fault brief|isolate|blackout|repeat|restart]    独立四域三车试验与离线验收'
    echo '  ./sim.sh sil-build    编译四域仿真桥、扰动插件和试验用无线进程'
    echo '  ./sim.sh joint matrix|clock|x1|w1|z1 [--shared-turn] [--profile nominal|mild|combo]   第六轮联合仿真和离线评分'
    echo '  ./sim.sh integrated x|z|w 物理种子 无线种子 [refresh|local20]    三车集成探索 120 秒及离线验收'
    echo '  ./sim.sh team 新工单名 新会话号 [x|z|w]    交叉走廊、折线挡墙或宽门房间，单轮常规 Wi-Fi'
    echo '  ./sim.sh build     重新编译模型和驱动'
    ;;
esac
