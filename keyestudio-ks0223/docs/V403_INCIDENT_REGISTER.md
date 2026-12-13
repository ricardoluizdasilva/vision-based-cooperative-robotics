# V403 — Registo de incidentes e riscos

**Atualização:** 4 de dezembro de 2026. Estados baseados nos relatos do operador; causa provável não equivale a causa comprovada.

| ID | Incidente | Ação e evidência | Estado |
|---|---|---|---|
| INC-001 | M2 acionado involuntariamente ao ligar | Corte de alimentação e reencaixe da expansão; ausência de movimento no stop e testes subsequentes normais | Resolvido operacionalmente; mecanismo elétrico não investigado |
| INC-002 | Ventoinha não arrancava | Pequeno plástico removido com pinça; ventoinha passou a funcionar | Resolvido |
| INC-003 | Wi-Fi/SSH indisponível | Monitor local, wlan0 reconhecido mas desconectado; perfil não encontrado, recriado, autoconnect/powersave configurados; warm boot 20:05:29 PASS | Recuperado; causa original e cold boot pendentes |
| INC-004 | Under voltage detected | Baterias colocadas a recarregar; testes posteriores 0x0, inclusive bancada integrada | Não reproduzido no arranque atual; causa raiz e carga real não validadas |
| INC-005 | Ficheiro motors.py ausente | Ruff E902; diretoria/ficheiro recriados | Resolvido |
| INC-006 | Importação circular motors.py | Traceback mostrou autoimportação; conteúdo corrigido, Ruff PASS e 14/14 unitários | Resolvido |
| INC-007 | Ficheiro acidental motors.pyes | Ficheiro de versão diferente, removido pelo operador após inspeção | Resolvido |

IDs 005–007 atribuídos nesta consolidação para rastreabilidade; não representam identificadores previamente registados. INC-003 e INC-004 podem estar relacionados, mas não há prova causal.

## Riscos abertos

| Risco | Consequência | Mitigação / condição de aceitação |
|---|---|---|
| ECHO potencialmente 5 V | Dano GPIO4 | Confirmar modelo e adaptação 3,3 V por esquema/medição adequada antes de ativar; adiar sensor |
| GPIO0/1 reservados HAT; boot/release | Estado motor não controlado | Verificar comportamento de arranque/encerramento e proteção independente; manter rodas suspensas |
| Watchdog apenas simulado | Movimento não interrompido perante falha de rede/processo | V404: cancelamento, proprietário único GPIO, supervisão e ensaios de falhas; corte físico independente |
| Alimentação sob carga e proteção células | Reset, falha de rede, descarga excessiva | Confirmar circuito de alimentação/proteção, medir tensão/corrente de forma apropriada; não combinar fontes sem isolamento |
| IP DHCP variável / perfil perdido | Perda de ligação | Reserva DHCP e backup root-only, verificar cold boot; sem retomada automática de MOVE |
| RTT P99 e overruns V402 | Atrasos de coordenação | Repetir ensaio de rede sob carga, ajustar parâmetros com dados, não presumir tempo real |
| Calibração e localização pendentes | Erro de trajetória e colisão | Validar ArUco ID1, geometria e deslocamentos supervisionados antes de cooperação |
| Logs e Git | Exposição de dados ou baseline incompleta | Rever logs, excluir segredos, commit explícito; não reescrever tag V402 publicada |

## Encerramento

A V403 é candidata a baseline de integração de motores em bancada, com exclusões explícitas. Não há aprovação de segurança para operação autónoma. Sensor ultrassónico, watchdog real e carga no chão não são considerados resolvidos. A V402 está publicada; commit/tag V403 e publicação dos documentos ainda dependem do operador.
