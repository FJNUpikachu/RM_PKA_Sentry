# RoboMaster 2027 通信协议 V1.0.0 - 0x0301 子内容 ID 0x0120 哨兵自主决策指令 (4 B, receiver_id=0x8080)

bool   confirm_resurrect                  # bit 0: 是否确认免费复活 (1=确认复活, 0=不确认)
bool   confirm_instant_resurrect          # bit 1: 是否确认兑换立即复活 (1=确认兑换, 0=不兑换)
uint16 projectile_exchange_target         # bit 2-12: 本地兑换发弹量目标值 (开局 0，单调递增)
uint8  remote_projectile_exchange_req     # bit 13-16: 远程兑换发弹量请求次数 (开局 0，每次 +1)
uint8  remote_hp_exchange_req             # bit 17-20: 远程兑换血量请求次数 (开局 0，每次 +1)
uint8  posture_cmd                        # bit 21-23: 修改姿态 (0=保持, 1=攻, 2=防, 3=移, 4=强化攻, 5=强化防, 6=强化移)
bool   confirm_energy_activate            # bit 24: 确认激活能量机关 (1=确认)

uint32 raw_cmd                            # 按协议位域打包后的 32-bit 原始指令字 (little-endian 4 B)
