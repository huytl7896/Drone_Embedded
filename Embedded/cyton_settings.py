"""Cyton four-channel configuration with register readback."""
import re,json,time

def registers(text):
    return {n:int(v,16) for n,v in re.findall(r'\b([A-Z][A-Z0-9_]*),\s*[0-9A-Fa-f]{2},\s*([0-9A-Fa-f]{2}),',text,re.M)}

def read_registers(board,directory,stage,on_progress):
    found={};required={f'CH{i}SET' for i in range(1,9)}|{'MISC1','BIAS_SENSP','BIAS_SENSN'}
    for attempt in range(3):
        if on_progress:on_progress(f'{stage}: register read {attempt+1}/3')
        text=board.config_board('?')
        (directory/f'{stage}-{attempt+1}.txt').write_text(text)
        found.update(registers(text))
        if required<=found.keys():return found
        time.sleep(.2)
        more=board.config_board('')
        (directory/f'{stage}-{attempt+1}-drain.txt').write_text(more)
        found.update(registers(more))
        if required<=found.keys():return found
    raise RuntimeError('Incomplete ADS readback; check radio link. No guessed settings applied.')

def configure(board,directory,on_progress=None):
    if on_progress:on_progress('Reading current ADS settings')
    before=read_registers(board,directory,'before',on_progress)
    if any('CH%dSET'%i not in before for i in range(1,9)) or 'MISC1' not in before:raise RuntimeError('Cannot read ADS registers; refusing to guess gain/input settings')
    srb1=int(bool(before['MISC1']&0x20));commands=[]
    for i in range(1,9):
        old=before['CH%dSET'%i];gain=(old>>4)&7;inp=0
        if gain>6:raise RuntimeError('Invalid gain setting')
        cmd=f'x{i}{int(i>4)}{gain}{inp}00{srb1}X';commands.append(cmd)
        if on_progress:on_progress(f'Configuring CH{i}: '+('ON / Bias Include OFF / SRB2 OFF' if i<=4 else 'OFF'))
    board.config_board(''.join(commands));time.sleep(.2)
    if on_progress:on_progress('Verifying channel and Bias registers')
    after=read_registers(board,directory,'after',on_progress)
    for i in range(1,9):
        expected=(before['CH%dSET'%i]&0x70)|(0x80 if i>4 else 0)
        if after.get('CH%dSET'%i)!=expected:raise RuntimeError(f'CH{i} settings verification failed')
    if after.get('BIAS_SENSP',255)&255!=0 or after.get('BIAS_SENSN',255)&255!=0:raise RuntimeError('Bias Include verification failed')
    result=dict(before=before,after=after,commands=commands,channels=[1,2,3,4],bias_include=False,srb2=False,gain_preserved=True,input_type="Normal",srb1_preserved=True)
    (directory/'hardware.json').write_text(json.dumps(result,indent=2));return result

