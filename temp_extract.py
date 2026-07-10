from pathlib import Path
src = Path('src/main_old.c')
text = src.read_text(encoding='utf-8')
start = text.find('int main()')
if start == -1:
    raise SystemExit('no int main found')
second = text.find('int main()', start + 1)
if second == -1:
    raise SystemExit('no second int main found')
body = text[start:second]
body = body.replace('int main()', 'int handle_arm_event(struct Arm_Event *arm_event)', 1)
body = body.replace('arm_event.', 'arm_event->')
header = '''#include "arm_state.h"
#include "log.h"
#include "can_control.h"
#include <math.h>

#define SET_NEXT_STATE(new_state) g_arm_state = new_state

'''
output = header + body
Path('src/arm_state.c').write_text(output, encoding='utf-8')
print('wrote', Path('src/arm_state.c').stat().st_size)
