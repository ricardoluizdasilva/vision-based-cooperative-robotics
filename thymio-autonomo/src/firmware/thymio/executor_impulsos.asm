
; =====================================================
; EXECUTOR LOCAL DE IMPULSOS - THYMIO II
; Versao experimental V306
;
; Duracao nominal: 500 ms
; Velocidades: -100, 0, 100, 200
;
; Estados:
; 0 = IDLE
; 1 = MOVING
; 2 = LOCKED
; =====================================================

wd.command: equ _userdata
wd.sequence: equ _userdata+1
wd.last_sequence: equ _userdata+2
wd.state: equ _userdata+3

    dc end_toc
    dc _ev.init, init
    dc _ev.timer0, timer0
    dc _ev.timer1, timer1
    dc _ev.button.center, button_center

end_toc:


; =====================================================
; INICIALIZACAO
; =====================================================

init:

    push.s 0
    store motor.left.target

    push.s 0
    store motor.right.target

    push.s 0
    store wd.command

    push.s 0
    store wd.sequence

    push.s 0
    store wd.last_sequence

    push.s 0
    store wd.state

    push.s 0
    store timer.period

    push.s 50
    store timer.period+1

    emit 103, wd.state, 1

    stop


; =====================================================
; CONSULTA DE COMANDOS
; =====================================================

timer1:

    ; Verificar se o botao central esta pressionado.

    load button.center
    push.s 1
    jump.if.not eq verificar_stop

    jump bloquear

verificar_stop:

    ; STOP tem prioridade.

    load wd.command
    push.s 4
    jump.if.not eq verificar_estado

    jump bloquear


verificar_estado:

    ; Se bloqueado, nao aceitar movimentos.

    load wd.state
    push.s 2
    jump.if.not ne manter_bloqueio

    ; Se estiver em movimento, rejeitar
    ; pedidos pendentes nao nulos.

    load wd.state
    push.s 1
    jump.if.not eq verificar_sequencia

    load wd.command
    push.s 0
    jump.if.not eq bloquear

    jump ignorar


verificar_sequencia:

    ; Nao existe pedido.

    load wd.command
    push.s 0
    jump.if.not ne ignorar

    ; Aceitar apenas sequencias crescentes.

    load wd.sequence
    load wd.last_sequence
    jump.if.not gt descartar

    ; Validar comando.

    load wd.command
    push.s 1
    jump.if.not eq verificar_esquerda

    jump preparar_frente


verificar_esquerda:

    load wd.command
    push.s 2
    jump.if.not eq verificar_direita

    jump preparar_esquerda


verificar_direita:

    load wd.command
    push.s 3
    jump.if.not eq verificar_lento

    jump preparar_direita

verificar_lento:
    load wd.command
    push.s 5
    jump.if.not eq bloquear
    jump preparar_lento

preparar_lento:
    callsub preparar_impulso
    push.s 100
    store motor.left.target
    push.s 100
    store motor.right.target
    jump confirmar


; =====================================================
; MOVIMENTO PARA A FRENTE
; =====================================================

preparar_frente:

    callsub preparar_impulso

    push.s 200
    store motor.left.target

    push.s 200
    store motor.right.target

    jump confirmar


; =====================================================
; ROTACAO PARA A ESQUERDA
; =====================================================

preparar_esquerda:

    callsub preparar_impulso

    push.s -100
    store motor.left.target

    push.s 100
    store motor.right.target

    jump confirmar


; =====================================================
; ROTACAO PARA A DIREITA
; =====================================================

preparar_direita:

    callsub preparar_impulso

    push.s 100
    store motor.left.target

    push.s -100
    store motor.right.target

    jump confirmar


; =====================================================
; PREPARAR IMPULSO
; =====================================================

preparar_impulso:

    load wd.sequence
    store wd.last_sequence

    push.s 0
    store wd.command

    push.s 1
    store wd.state

    ; Ativar temporizador antes dos motores.

    push.s 500
    store timer.period

    ret


confirmar:

    emit 100, wd.last_sequence, 1

    stop


descartar:

    push.s 0
    store wd.command

    stop


ignorar:

    stop


; =====================================================
; TERMINAR IMPULSO LOCALMENTE
; =====================================================

timer0:

    ; Parar sempre os motores.

    push.s 0
    store motor.left.target

    push.s 0
    store motor.right.target

    push.s 0
    store timer.period

    ; Nao desbloquear um executor bloqueado.

    load wd.state
    push.s 1
    jump.if.not eq ignorar

    ; Bloquear se existir um pedido pendente.

    load wd.command
    push.s 0
    jump.if.not eq bloquear

    ; Verificar novamente o botao central.

    load button.center
    push.s 0
    jump.if.not eq bloquear

    ; Concluir o impulso.

    push.s 0
    store wd.state

    emit 101, wd.last_sequence, 1

    stop

; =====================================================
; BOTAO CENTRAL
; =====================================================

button_center:

    load button.center
    push.s 1
    jump.if.not eq ignorar

    jump bloquear


; =====================================================
; PARAGEM E BLOQUEIO
; =====================================================

bloquear:

    push.s 0
    store motor.left.target

    push.s 0
    store motor.right.target

    push.s 0
    store timer.period

    push.s 0
    store wd.command

    push.s 2
    store wd.state

    emit 102, wd.last_sequence, 1

    stop

    manter_bloqueio:

    push.s 0
    store motor.left.target

    push.s 0
    store motor.right.target

    push.s 0
    store wd.command

    stop
