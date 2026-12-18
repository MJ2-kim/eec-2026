import re
src=open('orig.nsx',encoding='latin1').read()
models=src[src.index('*Models and Subcircuits:'):]
models=re.sub(r'\n\.END\s*$','\n',models.rstrip()+'\n')
# channel-1 circuit, boost replaced by ideal VG source
CH1='''CC1 0 NetC1_2 1n
CC2 0 NetC2_2 1n
CC3 0 NetC3_2 100n
CC4 0 NetC3_2 10u
CC5 NetC5_1 NetC5_2 10n
CC6 0 NetC3_2 10u
CC13 0 NetC3_2 100n
CC14 0 NetC3_2 10u
CC16 0 NetC3_2 10u
CC41 0 NetC3_2 10u
CC42 0 NetC3_2 100n
CC43 0 NetC43_2 10u
CC44 0 NetC43_2 100n
XD1 NetD1_1 NetC1_2 1SS357
XD2 NetC2_2 NetD2_2 1SS357
XD21 NetD21_1 NetD21_2 1N4739A
XD22 NetD22_1 NetD22_2 1N4739A
XD23 NetC5_2 NetD21_2 LL4148
XD24 NetC5_1 NetD22_2 LL4148
XNmos1 NetC1_2 0 NetNmos1_3 AO3400A
XNmos2 0 NetNmos2_2 NetC5_2 NetD21_1 NetC3_2 NetC3_2 NetC5_2 NetC5_2 AO4882
XNmos3 0 NetNmos3_2 NetC5_1 NetD22_1 NetC3_2 NetC3_2 NetC5_1 NetC5_1 AO4882
XNmos5 NetC2_2 0 NetD22_1 AO3400A
XNmos6 NetNmos1_3 0 NetD21_1 AO3400A
XNmos7 NetNmos1_3 0 NetNmos3_2 AO3400A
XNmos8 NetC2_2 0 NetNmos2_2 AO3400A
RR2 NetR2_1 NetC1_2 33k
RR3 NetD22_1 NetC43_2 4.7k
RR4 NetNmos1_3 NetR4_2 4.7k
RR5 NetD21_1 NetC43_2 4.7k
RR6 NetNmos3_2 NetR6_2 1K
RR7 NetNmos2_2 NetR6_2 1K
RR8 NetR2_1 NetD1_1 1k
RR9 NetR2_1 NetC2_2 4.7k
RR10 NetR2_1 NetD2_2 1k
RR21 NetC5_2 NetD21_1 100k
RR22 NetC5_1 NetD22_1 100k
* boost (U41, L41, D41, R41, R42) replaced by an ideal 16.25 V source (spec 4)
VVG NetC43_2 0 16.25
* logic supply 5 V
VV1 NetR4_2 0 5
'''
P=1.0638298e-3
def pulse(init,pv,delay,pw,per): return f'PULSE({init} {pv} {delay} 10n 10n {pw} {per})'
DIR_50 = pulse(5,0,'3m','500m','1')           # 5 -> 0 V at 3 ms
PWM_DC5='5'; PWM_DC0='0'
PWM_50 = pulse(0,5,0,'531.9049u','1.0638298m')
def case(name,title,load,pwm,dir_,supply,extra,tstop,tmax):
    s=[name,f'* {title}','* Generated 2026-12-19 from moter_diver_v4_test.nsx (2026-12-04) by the spec "altium simulation spec, 2026-12-18".',
       '* Channel 1 only. Gate supply VG is an ideal 16.25 V source. 10 uF values follow the board BOM.','.options MixedSimGenerated','',CH1]
    s.append('* signal generator outputs with 50 ohm series resistance (spec 1.4)')
    s.append(f'VDIR NetDIRS 0 {dir_}'); s.append('RSDIR NetDIRS NetR2_1 50')
    s.append(f'VPWM NetPWMS 0 {pwm}'); s.append('RSPWM NetPWMS NetR6_2 50')
    s.append(supply); s.append(load); s.append(extra)
    s.append('')
    pr=['{V(NetC5_2)} =PLOT(1) =AXIS(1) =UNITS(V)','{V(NetC5_1)} =PLOT(1) =AXIS(1) =UNITS(V)',
        '{V(NetC3_2)} =PLOT(2) =AXIS(1) =UNITS(V)','{V(NetVMS)} =PLOT(3) =AXIS(1) =UNITS(V)']
    if 'RIM' in load: pr.append('{V(NetLD)} =PLOT(3) =AXIS(1) =UNITS(V)')
    pr+=['{V(NetNmos2_2)} =PLOT(4) =AXIS(1) =UNITS(V)','{V(NetNmos3_2)} =PLOT(4) =AXIS(1) =UNITS(V)',
         '{V(NetD21_1)} =PLOT(5) =AXIS(1) =UNITS(V)','{V(NetD22_1)} =PLOT(5) =AXIS(1) =UNITS(V)',
         '{V(NetR2_1)} =PLOT(6) =AXIS(1) =UNITS(V)','{V(NetR6_2)} =PLOT(6) =AXIS(1) =UNITS(V)']
    s+=['.PROBE '+p for p in pr]
    s+=['','.OPTIONS METHOD=GEAR MAXORD=2','*Selected Circuit Analyses:',f'.TRAN {tmax} {tstop} 0 {tmax}','',models]
    s.append('* motor with back-EMF (spec 2.3): pin 1 is the terminal that is high before the DIR change')
    for nm,e in (('MOTOR_EMF54',5.4),('MOTOR_EMF6',6)):
        s.append(f'.SUBCKT {nm} 1 2\nRW 1 3 3.3\nLW 3 4 1m\nVEMF 4 2 {e}\n.ENDS {nm}')
    s.append('.MODEL DCLAMP D(IS=1e-12 N=0.5 RS=1m CJO=1n)\n')
    return '\n'.join(s)
IDEAL='* ideal bench supply 7.4 V, RIS (1 mohm) measures the supply current\nVV6 NetVMS 0 7.4\nRIS NetVMS NetC3_2 1m'
LIM='* current-limited bench supply (spec 3): 3 A limit, 7.4 V set point\n* clamp diode softened (N=0.5) so the solver converges; VSET is lowered by its drop (about 0.36 V) to keep VM near 7.4 V\nIILIM 0 NetVMS DC 3\nDCL NetVMS NetVSET DCLAMP\nVSET NetVSET 0 7.04\nRIS NetVMS NetC3_2 1m'
R1K='* load: 1 k resistor (spec 2.1); RIM (1 mohm) measures the load current\nRIM NetC5_2 NetLD 1m\nRLOAD NetLD NetC5_1 1k'
NOLOAD='* no load (spec 2.2)'
MOT=lambda e:f'* load: N20 motor with back-EMF {e} V (spec 2.3); RIM (1 mohm) measures the motor current\nRIM NetC5_2 NetLD 1m\nXMOT NetLD NetC5_1 MOTOR_EMF{str(e).replace(".","")}'
C=[('A','Case A: 1k resistor load, PWM DC 5 V, DIR 5 -> 0 V at 3 ms, ideal supply',R1K,PWM_DC5,DIR_50,IDEAL,'','6m','0.1u'),
   ('B','Case B: no load, PWM DC 0 V, DIR 5 -> 0 V at 3 ms, ideal supply',NOLOAD,PWM_DC0,DIR_50,IDEAL,'','6m','0.1u'),
   ('C1','Case C1: motor (EMF 5.4 V), PWM 50 % 940 Hz, DIR DC 5 V, ideal supply',MOT(5.4),PWM_50,'5',IDEAL,'','3.2m','0.1u'),
   ('C2','Case C2: C1 plus 100 nF across the motor terminals',MOT(5.4),PWM_50,'5',IDEAL,'* countermeasure: 100 nF across the motor terminals\nCADD NetC5_1 NetC5_2 100n','3.2m','0.1u'),
   ('D1','Case D1: motor (EMF 6 V), PWM DC 5 V, DIR 5 -> 0 V at 3 ms, 3 A current-limited supply',MOT(6),PWM_DC5,DIR_50,LIM,'','6m','0.1u'),
   ('D2','Case D2: D1 plus 470 uF (ESR 0.2 ohm) across VM-GND',MOT(6),PWM_DC5,DIR_50,LIM,'* countermeasure: 470 uF, ESR 0.2 ohm\nCBULK NetCB 0 470u\nRESR NetC3_2 NetCB 0.2','6m','0.1u')]
import os
os.makedirs('nsx',exist_ok=True)
for c in C:
    open(f'nsx/case_{c[0]}.nsx','w',encoding='utf-8',newline='\r\n').write(case(*c))
print('ok')
