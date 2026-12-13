
; =====================================================
; TESTE DO TEMPORIZADOR LOCAL ASEBA
;
; Motores permanentemente a zero.
; Temporizador de teste: 3000 ms.
; =====================================================

    dc end_toc
    dc _ev.init, init
    dc _ev.timer0, timer0

end_toc:

init:

    push.s 0
    store motor.left.target

    push.s 0
    store motor.right.target

    push.s 0
    store timer.period+1

    push 3000
    store timer.period

    stop

timer0:

    push.s 0
    store motor.left.target

    push.s 0
    store motor.right.target

    push.s 0
    store timer.period

    stop
