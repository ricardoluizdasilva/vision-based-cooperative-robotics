
; =====================================================
; TESTE DO PROTOCOLO DE COMANDOS ASEBA
;
; Todos os motores permanecem a zero.
; Simula a execucao de um impulso de 500 ms.
; =====================================================

wd.command: equ _userdata
wd.sequence: equ _userdata+1
wd.last_sequence: equ _userdata+2
wd.state: equ _userdata+3

    dc end_toc
    dc _ev.init, init
    dc _ev.timer0, timer0
    dc _ev.timer1, timer1

end_toc:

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

    stop


; =====================================================
; TIMER1: consultar pedidos
; =====================================================

timer1:

    ; Aceitar apenas quando IDLE.

    load wd.state
    push.s 0
    jump.if.not eq ignorar

    ; Ignorar sequencias repetidas.

    load wd.sequence
    load wd.last_sequence
    jump.if.not ne ignorar

    ; Aceitar apenas comando de teste 1.

    load wd.command
    push.s 1
    jump.if.not eq ignorar

    ; Registar sequencia aceite.

    load wd.sequence
    store wd.last_sequence

    push.s 0
    store wd.command

    push.s 1
    store wd.state

    ; Temporizador local de 500 ms.

    push.s 500
    store timer.period

    ; Confirmacao de rececao.

    emit 100, wd.last_sequence, 1

ignorar:

    stop


; =====================================================
; TIMER0: concluir pedido
; =====================================================

timer0:

    push.s 0
    store motor.left.target

    push.s 0
    store motor.right.target

    push.s 0
    store timer.period

    push.s 0
    store wd.state

    ; Confirmacao de conclusao.

    emit 101, wd.last_sequence, 1

    stop
