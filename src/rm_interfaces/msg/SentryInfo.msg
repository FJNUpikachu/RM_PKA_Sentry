# RoboMaster 2027 通信协议 V1.0.0 - 0x020D 哨兵自主决策信息同步 (1 Hz, 14 B)
# 同时附带自主复活/补给决策所需的伴随经济与赛程字段 (0x0208 / 0x0001 / 0x0003)

# --- sentry_info (bytes 0..3, uint32) ---
uint16 exchanged_projectile_allowance     # bit 0-10: 除远程兑换外，已成功兑换的允许发弹量
uint8  remote_projectile_exchange_count   # bit 11-14: 已成功远程兑换允许发弹量的次数
uint8  remote_hp_exchange_count           # bit 15-18: 已成功远程兑换血量的次数
bool   can_free_resurrect                 # bit 19: 当前是否可以确认免费复活 (1=可以, 0=否)
bool   can_instant_resurrect              # bit 20: 当前是否可以兑换立即复活 (1=可以, 0=否)
uint16 instant_resurrect_cost             # bit 21-30: 兑换立即复活需要花费的金币数

# --- sentry_info_2 (bytes 4..5, uint16) ---
bool   is_out_of_combat                   # bit 0: 当前是否处于脱战状态 (1=脱战, 0=交战中)
uint16 remaining_ammo_exchange            # bit 1-11: 队伍 17mm 允许发弹量的剩余可兑换数
uint8  current_posture                    # bit 12-13: 哨兵当前姿态 (1=进攻, 2=防御, 3=移动)
bool   can_activate_energy_mechanism      # bit 14: 己方能量机关是否能够进入正在激活状态
bool   is_enhanced_posture                # bit 15: 哨兵当前姿态是否为强化姿态 (1=是)

# --- sentry_info_3 (bytes 6..13, uint64) ---
uint8  attack_weakening_remain_sec        # bit 0-7: 进攻姿态弱化前剩余可持续时长 (秒)
uint8  defend_weakening_remain_sec        # bit 8-15: 防御姿态弱化前剩余可持续时长 (秒)
uint8  move_weakening_remain_sec          # bit 16-23: 移动姿态弱化前剩余可持续时长 (秒)
uint8  enhanced_attack_remain_sec         # bit 32-39: 强化进攻姿态剩余可持续时长 (秒)
uint8  enhanced_defend_remain_sec         # bit 40-47: 强化防御姿态剩余可持续时长 (秒)
uint8  enhanced_move_remain_sec           # bit 48-55: 强化移动姿态剩余可持续时长 (秒)

# --- 伴随经济与局势字段 (0x0208 / 0x0001 / 0x0003) ---
uint16 remaining_gold_coin                # 0x0208: 队伍剩余金币数
uint16 projectile_allowance_fortress      # 0x0208: 堡垒增益点提供的储备允许发弹量
uint16 stage_remain_time                  # 0x0001: 当前阶段剩余时间 (秒)
uint16 base_hp                            # 0x0003: 己方基地当前血量
