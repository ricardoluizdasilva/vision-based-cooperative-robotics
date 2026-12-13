"""EXP66V-R3 candidate for suspended-wheel bench only.
Preserves EXP66S firmware/timer, STOP and persistent confirmation.
Not integrated with arena coordinator; no automatic motion replay.
"""
import hashlib
import json
import math
import queue
import secrets
import sys
import time
from pathlib import Path

LEGACY = Path('/dados/projetos/mestrado_ai_estudos/robotica_visao/thymio_autonomo')
PROFILES = {(100,100):5, (-100,100):2, (100,-100):3}


def require(ok, reason):
    if not ok:
        raise RuntimeError(reason)


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def patch_asm(source, session):
    require(type(session) is int and 100 <= session <= 1800, 'BAD_SESSION')
    def replace(old, new):
        nonlocal source
        require(source.count(old) == 1, 'FIRMWARE_ANCHOR_CHANGED:'+old)
        source = source.replace(old,new,1)
    # The original commands, timer configuration, STOP, button and lock branches
    # are not modified. The additions store evidence only.
    replace('wd.state: equ _userdata+3', 'wd.state: equ _userdata+3\nwd.ack: equ _userdata+4\nwd.done: equ _userdata+5\nwd.session: equ _userdata+6')
    replace('emit 103, wd.state, 1', f'push.s 0\n    store wd.ack\n    push.s 0\n    store wd.done\n    push.s {session}\n    store wd.session\n    emit 103, wd.state, 1')
    replace('emit 100, wd.last_sequence, 1','load wd.last_sequence\n    store wd.ack\n    emit 100, wd.last_sequence, 1')
    replace('emit 101, wd.last_sequence, 1','load wd.last_sequence\n    store wd.done\n    emit 101, wd.last_sequence, 1')
    return source


def classify(data, session, seq, previous, command_id=5):
    require(type(command_id) is int and command_id in (2,3,5),'INVALID_EXPECTED_COMMAND')
    require(len(data)==7 and all(type(x) is int for x in data),'BAD_SNAPSHOT')
    command,requested,last,state,ack,done,boot=data
    require(boot==session,'WRONG_FIRMWARE_SESSION')
    require(state in (0,1),'LOCAL_LOCK_OR_BAD_STATE')
    require(command in (0,command_id),'UNEXPECTED_COMMAND')
    require(requested in (previous,seq) and last in (previous,seq) and ack in (previous,seq) and done in (previous,seq),'UNEXPECTED_SEQUENCE')
    if requested==last==ack==done==previous and state==0 and command==0:
        return 'PREVIOUS_IDLE'
    if requested==seq and last==ack==done==previous and state==0 and command==command_id:
        return 'PENDING'
    if requested==last==ack==seq and done==previous and state==1 and command==0:
        return 'ACK'
    if requested==last==ack==done==seq and state==0 and command==0:
        return 'DONE'
    raise RuntimeError('INCONSISTENT_PERSISTENT_STATE')


def self_test():
    p,s,b=1211,1212,812
    for data,expected in [([0,p,p,0,p,p,b],'PREVIOUS_IDLE'),([5,s,p,0,p,p,b],'PENDING'),([0,s,s,1,s,p,b],'ACK'),([0,s,s,0,s,s,b],'DONE')]:
        assert classify(data,b,s,p)==expected
    for data in ([0,s,s,2,s,s,b],[0,s,s,0,s,s,b+1],[0,s,s,1,s,s,b],[0,s,s,0,p,s,b],[0,s,s,0,s,p,b],[0,s+1,s,0,s,s,b],[4,s,s,0,s,s,b],[0,s,s,0,s,s]):
        try: classify(data,b,s,p)
        except RuntimeError: pass
        else: raise AssertionError(data)
    src='wd.state: equ _userdata+3\ninit:\n    emit 103, wd.state, 1\nconfirmar:\n    emit 100, wd.last_sequence, 1\ntimer0:\n    emit 101, wd.last_sequence, 1\n'
    out=patch_asm(src,b)
    assert 'store wd.ack' in out and 'store wd.done' in out and f'push.s {b}' in out
    try: patch_asm(src+'emit 101, wd.last_sequence, 1',b)
    except RuntimeError: pass
    else: raise AssertionError('AMBIGUOUS_PATCH_ACCEPTED')
    print('EXP66S BASE PROTOCOL CONTRACTS: 14/14 PASS (OFFLINE)')
    n=0
    for command in (2,3,5):
        for data,phase in (([0,p,p,0,p,p,b],'PREVIOUS_IDLE'),([command,s,p,0,p,p,b],'PENDING'),([0,s,s,1,s,p,b],'ACK'),([0,s,s,0,s,s,b],'DONE')):
            assert classify(data,b,s,p,command)==phase;n+=1
        for other in (2,3,4,5):
            if other==command:continue
            try:classify([other,s,p,0,p,p,b],b,s,p,command)
            except RuntimeError:n+=1
            else:raise AssertionError('WRONG_COMMAND_ACCEPTED')
    assert n==21
    print('EXP66V-R3 COMMAND STATE CONTRACTS: 21/21 PASS (OFFLINE)')


def signed16(value):
    require(type(value) is int and -32768 <= value <= 65535, 'INVALID_SPEED_WORD')
    return value - 65536 if value > 32767 else value


def observe_settling(read, check, duration=1.0, clock=time.monotonic, sleep=time.sleep):
    """Extra observation on suspended wheels only, after normal DONE/settle.
    No command is sent. Nonzero speeds are NOT accepted as stopped.
    Cached motor readings are diagnostic only; the original strict check and
    independent fresh telemetry confirmation remain mandatory.
    """
    deadline=clock()+duration
    rows=[]
    while True:
        check()
        state=read()
        require(state['left_target']==state['right_target']==0
                and state['timer_period']==[0,50] and state['button_center']==0,
                'UNSAFE_SETTLE_STATE:'+repr(state))
        row=dict(state, left_speed_signed=signed16(state['left_speed']),
                 right_speed_signed=signed16(state['right_speed']))
        rows.append(row)
        print('ROTATION SETTLE (cached diagnostic):',json.dumps(row),flush=True)
        remaining=deadline-clock()
        if remaining<=0:break
        sleep(min(.2,remaining))
    require(rows[-1]['left_speed_signed']==rows[-1]['right_speed_signed']==0,
            'ROTATION_RESIDUAL_SPEED_NOT_ZERO')
    return rows


def settling_self_test():
    good=dict(left_target=0,right_target=0,left_speed=0,right_speed=0,timer_period=[0,50],button_center=0)
    assert signed16(65534)==-2 and signed16(65535)==-1 and signed16(-2)==-2 and signed16(0)==0
    def scenario(rows):
        t=[0.0];i=[0]
        def read():
            value=rows[min(i[0],len(rows)-1)];i[0]+=1;return value
        def sleep(dt):t[0]+=dt
        return observe_settling(read,lambda:None,.4,lambda:t[0],sleep)
    assert scenario([dict(good,left_speed=65534),good])[-1]['left_speed_signed']==0
    for bad in (dict(good,left_speed=65534),dict(good,left_target=100),dict(good,timer_period=[500,50]),dict(good,button_center=1)):
        try:scenario([bad])
        except RuntimeError:pass
        else:raise AssertionError('UNSAFE_SETTLE_ACCEPTED')
    print('EXP66V-R3.1 SETTLING CONTRACTS: 6/6 PASS (synthetic only)')


def legacy_fingerprints():
    paths=['src/navegacao/controlar_thymio.py','src/navegacao/controlar_thymio_watchdog.py','src/navegacao/validar_comunicacao.py','src/firmware/thymio/executor_impulsos.asm','evidencias/watchdog/executor_impulsos_bytecode.json']
    return {name:digest(LEGACY/name) for name in paths}


def make_controller(expected=None):
    sys.path[:0]=[str(LEGACY/'src/navegacao'),str(LEGACY)]
    import controlar_thymio_watchdog as wd
    from controlar_thymio import ControladorThymio
    from validar_comunicacao import validar_comunicacao
    from thymiodirect.assembler import Assembler
    from thymiodirect.connection import Connection, Message
    require(all(wd.COMANDOS.get(profile)==cmd for profile,cmd in PROFILES.items()),'LEGACY_MOTOR_PROFILE_CHANGED')

    class PersistentController(wd.ControladorThymioWatchdog):
        def __init__(self):
            super().__init__()
            self.boot=100+secrets.randbelow(1701)
            self.first=1000+secrets.randbelow(24000)
            self.confirmed=0
            self.current=None
            self.snapshots=queue.Queue()
            self.events=[]
            self.event_fault=None
            self.raw_handler=None
            self.firmware_source_sha=None
            self.firmware_candidate_sha=None
            self.last_proof=None
            self.expected=expected
            self.legacy_sources=None
            self.device_uuid=None

        def check_link(self):
            self.validar_identidade_sessao()
            validar_comunicacao(self)
            require(not self.bloqueado and self.event_fault is None, self.event_fault or 'CONTROLLER_LOCKED')

        async def receive(self,node_id,event_id,args):
            if node_id!=self.node_id: return
            if event_id not in (100,101,102,103): return
            args=list(args)
            self.events.append(dict(event_id=event_id,args=args,received_ns=time.monotonic_ns()))
            if event_id==102:
                self.event_fault='LOCAL_ABORT_EVENT'
            elif event_id==103:
                if args!=[0] or self.current is not None or self.confirmed!=0:
                    self.event_fault='UNEXPECTED_READY_EVENT'
            elif len(args)!=1 or args[0] not in (self.current,self.confirmed) or args[0]==0:
                self.event_fault='UNEXPECTED_SEQUENCE_EVENT'
            elif sum(e['event_id']==event_id and e['args']==args for e in self.events)>1:
                self.event_fault='DUPLICATE_SEQUENCE_EVENT'

        def verificar_eventos_pendentes(self):
            require(self.event_fault is None,self.event_fault or 'EVENT_FAULT')
            return super().verificar_eventos_pendentes()

        def sample(self):
            self.check_link()
            stamp=time.monotonic_ns()
            self.conn.get_variables(self.node_id,self.base,7)
            deadline=time.monotonic()+.2
            while time.monotonic()<deadline:
                try:t,data=self.snapshots.get(timeout=max(.001,deadline-time.monotonic()))
                except queue.Empty:return None
                if t>=stamp:return (t,data)
            return None

        def ligar(self):
            self.legacy_sources=legacy_fingerprints()
            if self.expected is not None:
                require(self.legacy_sources==self.expected['legacy_sources'],'LEGACY_SOURCES_CHANGED_AFTER_BENCH')
            # Use the same connection/discovery and emergency stop as the baseline.
            self.raw_handler=Connection.handle_message
            old=self.raw_handler
            async def observed(connection,msg):
                if connection is self.conn and msg.source_node==self.node_id and msg.id==Message.ID_VARIABLES and msg.var_offset==self.base and len(msg.var_data)==7:
                    self.snapshots.put((time.monotonic_ns(),list(msg.var_data)))
                await old(connection,msg)
            Connection.handle_message=observed
            ControladorThymio.ligar(self)
            self.validar_identidade_sessao();ControladorThymio.parar(self)
            validar_comunicacao(self)
            source=wd.SOURCE.read_text(encoding='utf-8')
            compiled=json.loads(wd.COMPILED.read_text(encoding='utf-8'))
            candidate=patch_asm(source,self.boot)
            self.firmware_source_sha=digest(wd.SOURCE)
            self.firmware_candidate_sha=hashlib.sha256(candidate.encode()).hexdigest()
            with self.conn.input_lock:
                node=self.conn.remote_nodes[self.node_id]
                self.device_uuid=str(node.device_uuid)
                require(bool(self.device_uuid) and self.device_uuid!='None','MISSING_DEVICE_UUID')
                if self.expected is not None: require(self.device_uuid==self.expected['device_uuid'],'DIFFERENT_THYMIO_AFTER_BENCH')
                asm=Assembler(node,source);defs=asm.node_definitions();original=asm.assemble()
                require(original==compiled['bytecode'] and bool(original),'ORIGINAL_BYTECODE_MISMATCH')
                self.base=defs['_userdata']
                require(self.base==128 and self.base+7<=defs['_topdata'],'USERDATA_CAPACITY')
                bytecode=Assembler(node,candidate).assemble()
                require(0<len(bytecode)<=node.bytecode_size and bytecode!=original,'CANDIDATE_BYTECODE_INVALID')
            self.conn.on_user_event=self.receive
            self.conn.set_refreshing_coverage(wd.REFRESH_VARIABLES)
            self.validar_identidade_sessao();self.conn.set_bytecode(self.node_id,bytecode)
            time.sleep(.3);self.validar_identidade_sessao();validar_comunicacao(self)
            self.conn.reset(self.node_id);time.sleep(.1)
            self.validar_identidade_sessao();self.executor_carregado=True;self.conn.run(self.node_id)
            deadline=time.monotonic()+3.;good=0
            while time.monotonic()<deadline:
                row=self.sample()
                if row is not None:
                    if row[1]==[0,0,0,0,0,0,self.boot]:good+=1
                    else:good=0
                    if good==2:break
                time.sleep(.05)
            require(good==2,'INITIAL_PERSISTENT_STATE_NOT_CONFIRMED')
            time.sleep(wd.TEMPO_ESTABILIZACAO_S);self.verificar_imobilidade()
            print('EXP66S FIRMWARE READY; ORIGINAL BYTECODE VERIFIED; SESSION:',self.boot,flush=True)

        def impulso(self,esquerda,direita,duracao,deadline=None):
            try:
                require(self.executor_carregado and not self.bloqueado and self.current is None,'EXECUTOR_UNAVAILABLE')
                require(type(esquerda) is int and type(direita) is int and (esquerda,direita) in PROFILES and duracao==.5,'INVALID_BENCH_PROFILE')
                command_id=PROFILES[(esquerda,direita)]
                require(wd.COMANDOS.get((esquerda,direita))==command_id,'LEGACY_MOTOR_PROFILE_CHANGED')
                self.verificar_imobilidade();self.check_link()
                previous=self.confirmed
                seq=self.first if previous==0 else previous+1
                require(seq<=wd.MAX_SEQUENCE,'SEQUENCE_LIMIT')
                self.sequencia=seq;self.current=seq;self.last_proof=None
                require(deadline is not None and math.isfinite(deadline) and time.monotonic()<deadline,'EXPIRED_DISPATCH')
                t0=time.monotonic_ns()
                self.conn.set_variables(self.node_id,self.base,[command_id,seq]) # exactly one motion write
                until=time.monotonic()+3.;samples=[];done_count=0;ack_seen=False;done_ns=None;phase_rank=-1
                while time.monotonic()<until:
                    row=self.sample()
                    if row is not None:
                        stamp,data=row
                        if stamp>=t0:
                            phase=classify(data,self.boot,seq,previous,command_id)
                            rank=('PREVIOUS_IDLE','PENDING','ACK','DONE').index(phase)
                            require(rank>=phase_rank,'PERSISTENT_STATE_REGRESSION');phase_rank=rank
                            samples.append(dict(received_ns=stamp,data=data,phase=phase))
                            if phase=='ACK':ack_seen=True
                            if phase=='DONE':
                                require(stamp-t0>=450_000_000,'COMPLETION_TOO_EARLY')
                                done_count+=1;done_ns=stamp
                                if done_count==2:break
                            elif done_count:raise RuntimeError('COMPLETION_REGRESSION')
                    time.sleep(.04)
                require(done_count==2,'PERSISTENT_COMPLETION_TIMEOUT')
                time.sleep(wd.TEMPO_ESTABILIZACAO_S)
                settling=[]
                if command_id in (2,3):
                    def read_motor_cache():
                        with self.conn.input_lock:
                            node=self.conn.remote_nodes[self.node_id]
                            return dict(left_target=node.get_var('motor.left.target'),
                                right_target=node.get_var('motor.right.target'),
                                left_speed=node.get_var('motor.left.speed'),
                                right_speed=node.get_var('motor.right.speed'),
                                timer_period=list(node.get_var_array('timer.period')),
                                button_center=node.get_var('button.center'))
                    settling=observe_settling(read_motor_cache,self.check_link)
                final=self.verificar_imobilidade();self.check_link()
                self.confirmed=seq;self.current=None
                e=[x for x in self.events if x['args']==[seq]]
                ack=[x for x in e if x['event_id']==100];done=[x for x in e if x['event_id']==101]
                if ack and done:
                    interval=(done[0]['received_ns']-ack[0]['received_ns'])/1e9
                    require(.3<=interval<=.9,'ACK_DONE_INTERVAL_INVALID')
                else:interval=None
                proof=dict(sequence=seq,command=command_id,motor_profile=[esquerda,direita,500],confirmation_method='PERSISTENT_FIRMWARE_STATE',ack_persisted=True,done_persisted=True,ack_received=bool(ack),done_received=bool(done),ack_snapshot_while_active=ack_seen,ack_to_done_s=interval,dispatch_ns=t0,done_snapshot_ns=done_ns,session=self.boot,snapshots=samples,events=e,settling_diagnostic=settling,final_state=final)
                self.last_proof=proof;self.ultimo_impulso=proof
                print('EXP66V-R3.1 BENCH VERIFIED PERSISTENT SEQUENCE:',seq,'EVENTS:',bool(ack),bool(done),flush=True)
                return proof
            except BaseException:
                self.bloqueado=True;self.parar();raise

        def fechar(self):
            try: return super().fechar()
            finally:
                if self.raw_handler is not None:
                    Connection.handle_message=self.raw_handler;self.raw_handler=None

    return PersistentController()


def make_adapter(expected=None):
    from src.execution.thymio_physical import ThymioPhysicalAdapter
    class Adapter(ThymioPhysicalAdapter):
        def connect(self):
            require(not self.fault_latched and self.controller is None,'INVALID_ADAPTER_STATE')
            self.controller=make_controller(expected)
            try:
                self.controller.ligar();self.connected=True;return self.status()
            except BaseException:
                self.fault_latched=True;raise
    return Adapter()
