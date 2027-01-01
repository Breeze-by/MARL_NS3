"""Single-order scene metadata shared by the two offline viewers."""
import json


def scene_info(folder):
    plan = json.loads((folder / 'plan.json').read_text())
    slot, = plan['slots']
    case = slot['identity']
    name = {'x': '交叉走廊', 'z': '折线挡墙', 'w': '宽门房间', 'p': '侧龛柱廊'}.get(case[0], case)
    return case, name, 'rosorin' in plan
