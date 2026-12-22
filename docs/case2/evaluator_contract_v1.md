# Case 2 ? contratto evaluator v1

Data: 2026-10-15. Branch: `feature/case2-multi-robot-assembly`.
**Contratto v1: preflight e orchestrazione implementati; evaluator fisico non collegato. Nessun nuovo benchmark.**
Le regole definiscono la futura v1; i valori ancora da congelare sono dichiarati
nella sezione 8. Nessuna simulazione, ricerca IK o ottimizzazione eseguita qui.

## 1. Autorit? e convenzioni riutilizzate

Il prodotto corrente ha P0 preinstallato, sette task P1?P7 e una sola fixture.
Il [documento progettuale storico](multi_robot_assembly_design.md) a dieci parti,
due fixture e join non definisce il prodotto corrente. Autorit? attuali:

- [Manifest V2.1.1](../../assets/case2/electronic_control_box/v2_1_1/design_manifest.json),
  [validazione CAD](../../assets/case2/electronic_control_box/v2_1_1/validation_report.json)
  e [sweep nominale](../../assets/case2/electronic_control_box/v2_1_1/vertical_assembly_sweep_report.json).
- [Scena statica](../../src/thesis/benchmarks/case2_static_scene.py), versione
  esplicita `v2`, con [supporto P6 condiviso](../../src/thesis/benchmarks/case2_p6_source_fixture.py).
  Le altre source sono frame logici con pezzi fisici; il piedistallo P6 ? fisico.
- [Frame v1](../../assets/case2/task_frames/task_frame_spec_v1.json),
  [overlay v2](../../assets/case2/task_frames/task_frame_spec_v2.json) e
  [resolver](../../src/thesis/benchmarks/case2_task_frames.py).
- [Endpoint IK](../../src/thesis/benchmarks/case2_endpoint_ik.py),
  [ricerca campionata](../../src/thesis/benchmarks/case2_sampled_joint_path.py),
  [CLI diagnostica](../../scripts/case2/diagnostics/check_case2_sampled_joint_path.py),
  [CAD](../../scripts/case2/diagnostics/case2_p3_p0_cad_fallback.py) e
  [rilascio esatto](../../scripts/case2/diagnostics/case2_exact_goal_release.py).
  Sono componenti diagnostici, non l'evaluator completo della cella.

API Caso 1 ispezionate, senza modificarle:

| Livello | API esistente | Riuso compatibile e limite |
| --- | --- | --- |
| Candidate/layout | [industrial_kitting_layout.py](../../src/thesis/benchmarks/industrial_kitting_layout.py), `resolve_candidate`, `pose_spec_to_transform` | Dizionari `x/y/yaw`, trasformazioni esplicite. Il resolver a cinque risorse richiede un adapter Case 2 separato. |
| Domain | [industrial_kitting_domain.py](../../src/thesis/benchmarks/industrial_kitting_domain.py), `validate_layout_domain`, `rectangle_corners`, `rectangles_overlap` | Geometria 2D separata da IK/moto; yaw in `[-pi,pi)`, contatto di bordo ammesso. Non trasferire footprint o dominio Case 1. |
| Search space | [industrial_kitting_search_space.py](../../src/thesis/benchmarks/industrial_kitting_search_space.py), `IndustrialKittingSearchSpace.sample/crossover/mutate` | Variazione separata dalla fattibilit?. La codifica 15D non gestisce allocation o batch Case 2. |
| Problem | [industrial_kitting_problem.py](../../src/thesis/benchmarks/industrial_kitting_problem.py), `IndustrialKittingProblem` | Futuro `Case2Problem`: `benchmark_definition`, `search_space`, `sample_candidate(rng)`, `evaluate(candidate)`, `objective_value(evaluation)`. Nessuna nuova classe creata ora. |
| Evaluator | [industrial_kitting_benchmark.py](../../src/thesis/benchmarks/industrial_kitting_benchmark.py), `evaluate_industrial_kitting_candidate` | Campi `in_domain`, `motion_feasible`, `failure_reasons`, secondi/m?, `objective=None` se non feasible, risultati waypoint/segmenti. Non istanziare il validator Case 1 per Case 2. |
| Motion/time | [industrial_kitting_sequence_validator.py](../../src/thesis/evaluator/industrial_kitting_sequence_validator.py), [waypoint_motion_validator.py](../../src/thesis/evaluator/waypoint_motion_validator.py) | HOME, rappresentazioni equivalenti entro limiti e tempi triangolari/trapezoidali. Case 1 esclude il tempo gripper; il modello multi-robot richiede un proprio profilo. |
| Optimizer | [registry.py](../../src/thesis/optimization/registry.py), `run_optimizer`, `validate_optimization_result`; [random](../../src/thesis/optimization/random_search.py), [GA](../../src/thesis/optimization/genetic_search.py), [VLM](../../src/thesis/optimization/vlm_search.py) | `problem`, budget/seed, un record per chiamata. Confrontano scalari: non passare una tupla lessicografica. Nessuna integrazione attivata. |
| Risultati/cache | [random_checkpoint.py](../../src/thesis/optimization/random_checkpoint.py), [exact_evaluation_cache.py](../../src/thesis/benchmarks/exact_evaluation_cache.py), [metriche](../../src/thesis/benchmarks/industrial_kitting_metrics.py), [obiettivo](../../src/thesis/benchmarks/industrial_kitting_objective.py) | Record candidate/evaluation, cache esatta con copie, bbox XY. Non riusare chiave solo XY, pesi 0.5/0.5 o normalizzazioni Case 1. |

[LayoutEvaluator](../../src/thesis/evaluator/layout_evaluator.py) ? un evaluator
euristico storico: raggio di reachability e score AABB non costituiscono
l'autorit? del Caso 1 congelato n? una prova di moto Case 2.

## 2. Candidate, layout, allocation e schedule

Schema proposto `case2_candidate_v1`: JSON finito con quattro campi esatti:
`schema`, `layout`, `allocation`, `schedule`. Soglie, versioni fisiche, durate,
pose articolari e release policy non sono variabili del candidato: appartengono
alla definizione immutabile del problema, identificata da profilo/hash nell'output.

`layout`: dieci risorse, ognuna con `x`, `y`, `yaw` finiti: `UR5e_base`,
`Fanuc_base`, `source_P1`?`source_P7`, `assembly_fixture`. Sono **30 variabili
continue**, non le 42 della proposta storica. Metri, radianti, world destrorso;
RPY = `Rz(yaw) @ Ry(pitch) @ Rx(roll)`. Z e roll/pitch fissati dalla scena:
basi/source frame a Z=0.75 m, origine fixture/assembly a Z=0.77 m.
Non confondere il source frame P6 a Z=0.75 con il pezzo P6 a Z=0.783.

Resolver futuro, senza alterazione degli asset:

- `T_world_part_source = T_world_source @ T_source_part`;
- `T_world_part_goal = T_world_fixture @ T_fixture_assembly @ T_assembly_part`;
- trasformazioni locali da scena/manifest; P0 segue la fixture, tavolo fisso;
- il piedistallo P6 segue rigidamente `source_P6` con le trasformazioni relative
  attuali: non ? un'undicesima risorsa libera;
- waypoint risolti dai frame locali per il nuovo layout, non edit dei waypoint
  world registrati. Nessun cambio a grasp locali, geometria o DAG.

Dominio: footprint completi entro il tavolo corrente `x?[-1.2,1.2] m`,
`y?[-0.7,0.7] m`, senza sovrapposizione interna tra risorse distinte. Controllare
footprint ruotati, non soli centri. Dimensioni dalla definizione Case 2: soli
link fissi di montaggio per le basi, `footprint_dimensions_m` per le source
includendo il supporto P6, unione degli elementi per la fixture. Bracci/inviluppi
di moto non sono footprint. Contatti interni P0/fixture e pezzo/supporto non
sono sovrapposizioni tra risorse indipendenti. Il descrittore delle basi e' ora definito dalla policy
`case2_mounting_collision_projection_v1`, descritta in
[impronte di montaggio v1](base_footprint_domain_v1.md): mesh collision dei soli
link fissi UR5e e primitive del solo link base del proxy Fanuc. Margine di
dominio aggiuntivo zero; il padding Fanuc esistente e' gia' incluso. Queste sono
impronte conservative dei modelli disponibili, non certificazioni del robot
reale o dei suoi fissaggi. Fonte non leggibile/affidabile mantiene il controllo
incompleto, senza inventare un ingombro sostitutivo.

Schema/tipi errati, chiavi extra, yaw fuori dominio, allocation o schedule
malformati danno `in_domain=false`, motivo registrato e nessuna IK. La frontiera
pubblica Case 2 converte anche gli errori strutturali in rifiuti registrabili;
Case 1 pu? invece sollevare eccezioni per candidate malformate. Errori di asset
o profilo sono `configuration_error`, non rifiuti fisici. Nessuna riparazione
o normalizzazione implicita dello yaw durante `evaluate`.

### Allocation e capability

`allocation` contiene esattamente P1?P7, ognuno con `robot` e `grasp_variant`.
Registro di proposte iniziale:

| Task | Proposta nominale | Ulteriore proposta ammessa nel dominio |
| --- | --- | --- |
| P1, P2, P4, P5, P7 | `Fanuc`, `nominal` | Nessuna nella v1 iniziale |
| P3 | `UR5e`, `nominal` | Nessuna nella v1 iniziale |
| P6 | `UR5e`, `nominal` | `Fanuc`, `P6_X_minus_candidate` |

P6?Fanuc ? la variante di `endpoint_tasks()` derivata dal
[grasp laterale v2](../../assets/case2/task_frames/fanuc_lateral_candidates_v2.json)
e dalla source condivisa: **proposta da verificare fisicamente, non gi? feasible**.
Nessuna duplicazione del pezzo, cambio tool in ciclo o handover.
Il dominio controlla che la proposta esista nel registro; non richiede che sia
gi? validata. La capability verifica compatibilit? grasp/tool, apertura,
contatto utile, ingombro, modello di tenuta e payload ammessi, separando `pass`,
`fail`, `unresolved`. Le etichette `validated_eligible_robots` dei frame non
provano tenuta, payload, IK o moto completo. Dati fisici obbligatori mancanti
restano unresolved. Altre allocation sono `unsupported_assignment_proposal`,
non una dimostrazione di impossibilit? fisica del robot.

### Ordine, parallelismo e stato d'attesa

DAG del manifest, P0 inizialmente soddisfatto: `P0?P1?P2?P3`,
`P0?P4?P5?P6`, `P3?P7`, `P6?P7`. Nessun task P0 o join aggiuntivo.
Codifica concreta v1: `schedule.mode="synchronized_batches_v1"`,
`waiting_state="HOME_open_empty"`, `batches` lista ordinata di liste di task.
Ogni task compare una volta; batch non vuoti di 1?2 task, robot distinti nello
stesso batch, predecessori non-P0 tutti in batch precedenti. I task nello stesso
batch partono insieme; l'ordine della lista interna non li serializza. Per
serializzare usare due batch. Niente start/end arbitrari, preemption o attese
interne al trasporto nella v1.

Ogni task ? HOME-to-HOME:
`HOME_start?pre_grasp?grasp?retreat_pick?pre_place?place?retreat_place?HOME_end`.
Chiusura/attivazione e release sono eventi espliciti. Il batch termina quando
tutti i suoi robot sono HOME, tool aperto/off e senza pezzo. Il robot che termina
prima attende HOME; quello non assegnato vi resta per tutto il batch.

HOME ? la configurazione esatta di
[UR5E_HANDE_KITTING_CONFIG](../../src/thesis/configs/robot_config.py) e
[robot_config Fanuc](../../src/thesis/configs/case2_fanuc_vacuum_config.py)
(attualmente sei zeri Fanuc), riferita alla base risolta. `HOME?pre_grasp`,
`retreat_place?HOME` e attese vengono verificati contro inventario reale,
altro robot, tool e pezzi. Non si teletrasporta un robot a HOME, n? basta lo
snapshot HOME iniziale dopo nuovi depositi. La barriera HOME ? conservativa;
parking alternativi e connessioni dirette tra task sono rinviati a v2.

La fixture unica non dimostra n? esclude il parallelismo. Il contratto propone
accessi concorrenti ai rami come ipotesi da verificare temporalmente, senza
importare il mutex globale della vecchia proposta. Interlock reali eventualmente
richiesti devono essere dichiarati nel profilo risorse prima del freeze.

## 3. Pipeline deterministica ed economica

Ordine obbligatorio, con interruzione del lavoro non pi? necessario:

1. **Dominio/precedenze:** schema, risorse, footprint, allocation registrata,
   DAG e batch. Nessun motore fisico.
2. **Capability di presa:** soltanto le proposte scelte, su source/pezzi risolti.
   Clearance tool non equivale a tenuta/payload certificati: la fidelity del
   profilo delimita ci? che un PASS pu? affermare.
3. **IK endpoint:** sei waypoint per task, limiti articolari esatti, FK e
   collisioni self/tool/ambiente. Conservare i candidati entro budget per
   cercare connessioni coerenti, non scegliere endpoint indipendenti.
4. **Segmenti/trasporto:** catene tra endpoint, chiusura, attachment effettivo,
   trasporto, release e HOME. L'altro robot a HOME ? solo un filtro preliminare.
5. **Collisioni temporali:** replay congiunto di entrambi i robot, tool e pezzi,
   comprese attese, attuazioni e ritorni HOME.
6. **Makespan/area:** obiettivo soltanto per il piano che supera gli stadi.
   L'area pura pu? essere calcolata dopo il dominio, ma non rende feasible il moto.

### Inventario e ricerca limitata

Stato unico persistente: ogni pezzo ? alla source, trasportato da un solo robot
o rilasciato al goal. Installazioni e rimozioni seguono gli eventi reali.
Controllare tutte le parti presenti, anche quelle di rami fratelli gi? installate
e l'altro pezzo in moto, non solo `required_installed_parts(task)`.
I diagnostici indipendenti attuali non soddisfano da soli questo replay globale:
l'evaluator dovr? aggiungerlo, senza cambiare i frame. Una collisione contro
l'altro robot ipotizzato HOME ? bloccante solo negli intervalli in cui quello
? realmente HOME. Se il batch lo prevede in moto, quel witness preliminare non
pu? da solo eliminare la catena: serve la verifica contro la posa sincronizzata.
La logica attuale di `TaskScene` con passivo sempre HOME richiede quindi un
adapter temporale Case 2, non un'estensione implicita del suo PASS/FAIL.

Ordine riproducibile: task per batch/ID, waypoint nell'ordine della catena,
branch/seed indicizzati, rappresentazioni 2pi esatte entro limiti ordinate per
movimento L1 dal predecessore e poi ID. Niente planner casuale nascosto.
Se due catene individualmente valide collidono nel replay simultaneo, provare
la successiva coppia in ordine deterministico entro il budget comune. Il primo
prodotto di catene fallito non dimostra impossibilit? del batch. Non spostare
automaticamente task tra batch: quello sarebbe un altro candidato.

Profilo di ricerca **proposto da congelare**, non nuovi parametri implementati:

| Voce | Regola proposta |
| --- | --- |
| UR5e IK | Solver analitico corrente, quattro valori singolari q6 da `SEARCH`, radici/seed e rappresentazioni identificati senza merge approssimato. |
| Fanuc IK | `SEARCH`: seed 1701, HOME/midpoint + 24 seed uniformi; al massimo 500 iterazioni proposta e 500 refinement per seed; nessun seed adattivo supplementare. |
| FK | Soglie correnti: posizione 1e-4 m, orientamento 1e-3 rad; mapping FK separato 2e-6 m / 2e-5 rad. Non sono epsilon di collisione. |
| Segmenti | `n=max(10,ceil(max(abs(q1-q0))/0.025))`, alpha=0?1 inclusi; stessa interpolazione articolare diagnostica. |
| Endpoint | 128 target IK distinti per candidato, massimo 32 candidati conservati per target in ordine documentato; ogni troncamento va registrato. |
| Connessioni | 512 edge distinti, massimo 20.000 snapshot articolari totali, inclusi eventi e HOME. |
| CAD | 512 pose/coppie distinte, ciascuna verificata nei due ordini Boolean. |
| Replay temporale | 20.000 timestamp congiunti; griglia base <=0.02 s, tutti i knot/eventi e raffinamento deterministico per delta articolare <=0.025 rad. |

I contatori logici, non il wall-clock, determinano l'esaurimento ordinario.
I cap di chiavi distinte consultate valgono anche per una hit da cache gi? calda;
le ripetizioni della stessa chiave nella valutazione non consumano un'altra
chiave logica. I contatori di lavoro backend eseguito sono separati: una hit
non esegue di nuovo solve/Boolean/query. Cos? cache calda e fredda non cambiano
la porzione di ricerca ammessa o l'esito deterministico a parit? di profilo.
Un watchdog interrompe con `execution_interrupted`, mai con un FAIL fisico
variabile con la velocit? della macchina. Profilo, seed, ordine e consumi vanno
registrati. I limiti evaluator sono distinti dal budget candidate dell'optimizer.

Un witness dimostra collisione **per quella posa/segmento/ramo**. Non dimostra
l'impossibilit? dell'intero task o di altri percorsi. `budget_exhausted`,
`no_solution_found_with_search`, `finite_sampled_family_exhausted` e
`unresolved_collision_query` significano fattibilit? non stabilita, anche se il
boolean compatibile ? `motion_feasible=false`. Errore CAD resta unresolved;
query concava vuota non prova clearance. PASS = `sampled_motion_feasible`,
non certificazione continua, dinamica o di sicurezza industriale.

### Rilascio e coppie concave

Il profilo sceglie esplicitamente `deterministic_exact_goal_pose`; non ? una
variabile dell'optimizer. Nei campioni intermedi il pezzo ?
`T_world_TCP_effettivo @ T_TCP_part_catturato_alla_presa`; volume positivo blocca.
Solo al waypoint PLACE che rilascia il pezzo:

1. registrare posa trasportata, goal e scarto completo XYZ/orientamento;
2. verificare giunti, FK e collisioni robot/tool; la posa trasportata finale ?
   un witness, non una dichiarazione di clearance del pezzo pre-release;
3. assegnare esattamente il goal manifest, aprire/off il tool e verificare lo
   stato post-release, senza esenzione generica dei contatti tool/pezzo;
4. per P3?P0/P1/P2 installati, STEP V2.1.1 alle pose world post-release:
   booleane valide in entrambi gli ordini e volume 0 consentono la coppia;
   positivo = collisione, errore/indeterminazione = unresolved.

Il profilo tool fisico usa la ventosa v2-candidate da 12 mm. Il nome del profilo
frame `fanuc_vacuum`, ereditato dalla spec v1, non autorizza a caricare di nascosto
il tool v1: modello effettivo e grasp risolto devono essere entrambi registrati.

Il salto geometrico al goal ? un evento dichiarato; non ? interpolato n?
applicato ai campioni intermedi. Residuo misurato senza epsilon, rounding o
soglia di snap aggiunta. L'overlap P3?P2 della posa trasportata registrata non
viene riscritto come zero: il post-stato ? una posa diversa.
Altre coppie concave richiedono un'autorit? CAD nominata/versionata oppure
restano unresolved. Un report CAD nominale ? riutilizzabile solo per esatte
pose relative coperte e hash coerenti; mai per robot, tool, nuova fixture o pose
trasportate generiche. Nessun blanket collision filter.

Per eventi simultanei: controllare il pre-stato congiunto, applicare insieme
gli eventi allo stesso timestamp, poi controllare l'intero post-stato. L'ordine
tecnico per ID non deve far sparire pezzi n? saltare collisioni fra essi.

### Cache

Riusare il principio Case 1 di chiave esatta e risultati copiati, non la chiave
hardcoded solo XY. Nessun rounding/quantizzazione. Identit? tipizzate:

- valutazione: candidato completo, inclusi allocation/batch, profilo e hash di
  tutti gli input e implementazioni; diversa release policy invalida la cache;
- endpoint/edge: robot/base, tool/grasp, giunti, target, attachment, inventario e
  pose ambiente/altro robot, fase, collision policy e limiti di ricerca;
- CAD: ID coppia, hash STEP, entrambe le matrici world float64 esatte, kernel e
  policy; conservare anche unresolved all'interno della stessa valutazione;
- tempo/replay: catene, profilo cinematico e attuazioni, offset, inventario,
  eventi e griglia. Risultati con l'altro robot HOME non valgono quando si muove.

Backend isolato, reset deterministico e cleanup; niente resetSimulation globale.
Un checkpoint di budget piccolo non diventa una prova ottenuta con budget grande.

## 4. Temporizzazione, makespan, area e obiettivo

Per ogni segmento usare una funzione scalare comune `s(t)`:
`q(t)=q0+s(t)*(q1-q0)`, triangolare/trapezoidale, zero velocit? ai waypoint.
Per delta non nulli: `v_s=min(v_j/abs(delta_j))`,
`a_s=min(a_j/abs(delta_j))`; gli altri giunti restano fissi. Cos? il replay segue
la stessa curva articolare verificata. Profili per giunti indipendenti potrebbero
cambiarla. Con limiti uniformi ? compatibile con i tempi sincronizzati Case 1.
Limiti Fanuc e tempi tool non si copiano dall'UR5e.

Il profilo fornisce limiti v/a per robot e durate di apertura, chiusura,
vacuum-on/off e modello di holding ammesso. Dato obbligatorio mancante =
configuration_error; nessuna azione gratis implicitamente. Il salto al goal ?
istantaneo nel modello geometrico; l'azione tool occupa tempo e robot. Durante
l'azione il pezzo rilasciato resta al goal, il tool segue lo stato discreto
versionato; niente caduta dinamica. Dichiarare la fidelity anche di tale modello.

`start_b=end_(b-1)`, `end_b=start_b+max(duration_task_i)` con task HOME-to-HOME;
`start_0=0`. Il makespan ? l'ultimo end, include azioni, ingressi/uscite e attese,
non la somma dei tempi dei robot. Il predecessore ? disponibile al batch
successivo dopo la barriera HOME. Tutti i campioni del percorso vengono mappati
sull'asse dei tempi tramite `s(t)`; il replay include i knot di entrambi i robot,
la griglia temporale e i pre/post degli eventi discontinui.

Area: bbox XY assiale dell'unione dei footprint delle **dieci risorse**, m?,
incluse riserve logiche source e supporto P6 nella sua risorsa. Escludere il
tavolo intero, workspace e inviluppo dei bracci. Restituire bbox e contributi.
Per un layout in dominio ma moto non stabilito, area disponibile solo come
diagnostico; nessun obiettivo attribuito per compensare un fallimento di moto.

Raccomandazione v1: confronto esatto dei feasible per
`ranking_key=[makespan_s,workcell_area_m2]`, makespan primario e area per parit?.
`objective=makespan_s`, `cycle_time_s=makespan_s` sono proiezioni scalari
compatibili con `Problem.objective_value`, ma **non codificano il tie-break area**.
Gli optimizer correnti richiedono un adapter/comparatore Case 2 futuro per tale
ordinamento. `T_hat/A_hat` null finch? mancano riferimenti Case 2 congelati;
niente somma pesata, pesi Case 1 o calibrazione adattiva.

## 5. Output v1

`case2_evaluation_v1`, JSON finito, senza Infinity come penalit?. Campi obbligatori,
eventualmente null o liste vuote:

| Campo | Tipo / semantica |
| --- | --- |
| `schema`, `candidate`, `candidate_sha256`, `evaluation_profile_id`, `profile_sha256` | Versione, copia originale e identit? del problema. |
| `in_domain` | Boolean per schema, dominio, registro allocation e DAG. Non significa reachability. |
| `motion_feasible` | True solo per piano completo verificato secondo la fidelity dichiarata. False include non stabilito. |
| `evaluation_status` | `sampled_motion_feasible`, `domain_rejected`, `not_established`, `configuration_error`, `execution_interrupted`. |
| `failure_reasons` | Lista di stringhe/codici stabili, convenzione compatibile Case 1. |
| `failure_details` | `stage`, `code`, resource/task/segmento/robot/coppia, indice/alpha/time, `evidence_kind`, witness e budget; non applicabili null. |
| `makespan_s`, `cycle_time_s` | Numeri uguali se feasible; altrimenti null. Tempi fisici parziali solo in diagnostica. |
| `task_durations_s`, `robot_timing`, `schedule_result` | Moto/azioni/HOME per task, busy/wait per robot, batch start/end ed eventi; parziali con `complete=false`. Nessuna media fittizia dei task. |
| `workcell_area_m2`, `workcell_bbox`, `resource_footprints` | Misure pure se dominio valido e descrittore disponibile, altrimenti null. |
| `objective`, `ranking_key`, `T_hat`, `A_hat` | Obiettivo e chiave solo se feasible; normalizzazioni null come sopra. |
| `task_results`, `waypoint_results`, `segment_results`, `temporal_results` | Capability/IK/catena per task, seed/ramo/giunti, FK/limiti, TCP/pezzo/attachment, inventario, campioni, collisioni, release e timestamp congiunti. |
| `versions` | CAD 2.1.1, scena v2, frame v2+base v1, robot URDF/proxy, Hand-E, vacuum v2-candidate 12 mm, grasp/allocation registry, release policy, profili domain/search/time/temporal/collision/capability; versioni backend e hash input/implementazioni. |
| `computation` | Wall-time totale/per stadio distinto dal tempo piano; solver/seed/iterazioni, endpoint/branch/edge tentati, pose query/timestamp, CAD verifiche/Boolean, cache hit/miss/tempo, cap/consumi/esaurimenti e cleanup. |
| `validation_scope` | Fidelity, campionamento, assenza di certificazione continua/dinamica e aspetti unresolved. |

Stati task/segmento: `not_run`, `pass_sampled`, `collision_witness`,
`search_exhausted`, `budget_exhausted`, `unresolved`, `configuration_error`.
Il PASS di un task richiede tutte le fasi/eventi e ritorno HOME e pu? essere
invalidato dal replay temporale. Task non raggiunti restano `not_run` con motivo.
Conservare almeno un witness completo per rifiuto e dati necessari al replay,
senza arrotondare le pose per ricostruirle.

Contenitore optimizer futuro, coerente con Case 1: `method`, `seed`, `budget`,
`records`, `best_candidate`, `best_evaluation`, `best_objective`,
`best_evaluation_index`. Record: `evaluation_index`, `candidate`, `evaluation`,
`objective`, `best_objective_so_far`. Rifiuti e non stabiliti consumano comunque
una valutazione; nessun feasible implica best null. Cache hit resta una chiamata
registrata con costo backend zero. Nessun optimizer viene implementato qui.

## 6. Candidato nominale completo sul riferimento 42/42

Basi copiate senza arrotondamento da `exact_base_poses` del report locale ignorato
`results/case2/endpoint_ik/opposite_ur5e_shift20mm_comparison.json`, layout
`opposite_ur5e_shift20mm_candidate`, prodotto dalla
[CLI confronto basi](../../scripts/case2/diagnostics/check_case2_base_translation_candidate.py).
Source/fixture dal builder scena. Il 42/42 riguarda **7?6 endpoint nominali**,
non tutte le allocation, catene complete, capability fisiche o collisioni
sincronizzate. Non ? una valutazione positiva secondo questo nuovo contratto.

```json
{
  "schema": "case2_candidate_v1",
  "layout": {
    "UR5e_base": {"x": -0.33351275001880626, "y": -0.48867875501291363, "yaw": 0.96007},
    "Fanuc_base": {"x": 0.35, "y": 0.5, "yaw": -2.181522},
    "source_P1": {"x": -0.4, "y": -0.09, "yaw": 0.0},
    "source_P2": {"x": -0.22, "y": -0.22, "yaw": 0.0},
    "source_P3": {"x": -0.03, "y": -0.22, "yaw": 0.0},
    "source_P4": {"x": 0.17, "y": -0.22, "yaw": 0.0},
    "source_P5": {"x": 0.39, "y": -0.18, "yaw": 0.0},
    "source_P6": {"x": 0.4, "y": 0.015, "yaw": 0.0},
    "source_P7": {"x": -0.4, "y": 0.18, "yaw": 0.0},
    "assembly_fixture": {"x": 0.0, "y": 0.16, "yaw": 0.0}
  },
  "allocation": {
    "P1": {"robot": "Fanuc", "grasp_variant": "nominal"},
    "P2": {"robot": "Fanuc", "grasp_variant": "nominal"},
    "P3": {"robot": "UR5e", "grasp_variant": "nominal"},
    "P4": {"robot": "Fanuc", "grasp_variant": "nominal"},
    "P5": {"robot": "Fanuc", "grasp_variant": "nominal"},
    "P6": {"robot": "UR5e", "grasp_variant": "nominal"},
    "P7": {"robot": "Fanuc", "grasp_variant": "nominal"}
  },
  "schedule": {
    "mode": "synchronized_batches_v1",
    "waiting_state": "HOME_open_empty",
    "batches": [["P1"], ["P2"], ["P3", "P4"], ["P5"], ["P6"], ["P7"]]
  }
}
```

Il batch `[P3,P4]` propone UR5e/Fanuc concorrenti: il DAG lo ammette, la fisica
non ? stata verificata qui. La variante P6?Fanuc sostituisce solo
`allocation.P6` con `{"robot":"Fanuc","grasp_variant":"P6_X_minus_candidate"}`;
lo schedule resta strutturalmente valido. La variante non eredita il 42/42
nominale n? il PASS dell'edge P3 isolato. Non si attribuisce feasibility al JSON.

## 7. Due esempi invalidi senza simulazione

Trasformazioni esatte del JSON completo sopra; ogni campo non indicato resta
identico. Non sono nuovi formati di candidato.

1. **Fuori dominio:** sostituire `layout.source_P7.x` con `2.0`.
   La risorsa ? fuori dal tavolo, che termina a X=1.2 m, anche prima del
   semingombro. Atteso `in_domain=false`, `evaluation_status=domain_rejected`,
   motivo `resource_footprint_outside_table`, stage `domain`, resource `source_P7`;
   `motion_feasible=false`, makespan/objective null e contatori IK/moto/CAD a zero.
2. **Precedenza violata:** sostituire `schedule.batches` con
   `[["P2"],["P1"],["P3","P4"],["P5"],["P6"],["P7"]]`.
   Ogni task compare una volta e i robot sono distinti nel batch parallelo,
   ma P2 precede P1. Atteso `in_domain=false`, `domain_rejected`, motivo
   `dag_precedence_violated` per P1?P2; stessi campi null e nessuna chiamata fisica.

## 8. Decisioni aperte e raccomandazioni

| Decisione da congelare | Raccomandazione concreta |
| --- | --- |
| Attesa e setup | Batch HOME-to-HOME qui definiti; check di attese e trasferimenti, costo HOME incluso. Rinviare parking arbitrario e connessioni dirette a v2. |
| Fixture e parallelismo | Proposte concorrenti tra rami con replay congiunto. Se esiste un interlock reale, esplicitarlo come mutex e rifiutare batch incompatibili prima dell'IK; non importarlo implicitamente dai documenti storici. |
| Footprint di dominio | Risolto per i modelli esistenti con `case2_mounting_collision_projection_v1`: solo basamenti fissi, fonti/hash/frame e margini documentati. Resta separata la qualificazione dei robot e fissaggi reali; fonte mancante mantiene il preflight incompleto. |
| Tenuta/payload e P6?Fanuc | Separare fidelity geometrica da capability fisica. Richiedere evidenza tool/part/payload oppure assunzione modellistica approvata/versionata; dato obbligatorio mancante = unresolved. |
| Tempi robot/tool | Congelare limiti v/a per robot e durate azioni con fonti. Non copiare velocit? UR5e al Fanuc o dichiarare misurata una stima cinematica. |
| Budget economico | Partire dai cap della sezione 3 e congelarli prima dei confronti. Calibrazione futura separata; nessuna ricerca completa lanciata per scrivere il contratto. |
| Release | Adottare esplicitamente `deterministic_exact_goal_pose`, witness pre/post e CAD nominato; mantenere opt-in fino a implementazione/verifica dell'evaluator. Non convertire il residuo in un nuovo gioco CAD. |
| Collisioni concave/proxy | Fallback nominati e provenienza; unresolved se query non affidabile. Proxy Fanuc non certificato del robot reale: fidelity esplicita nei risultati. |
| Obiettivo/optimizer | Makespan primario, area tie-break, campi scalari compatibili. Comparatore Case 2 futuro; nessun peso arbitrario o cambiamento al registry ora. |

Le raccomandazioni non sono verifiche di fattibilit?. Un profilo eseguibile
richieder? valori/hashes mancanti: nessun default silenzioso per trasformare
questa specifica in una valutazione positiva.


## 9. Prima implementazione: solo parsing e preflight economico

API implementate separatamente dal futuro evaluator fisico:

- [case2_candidate.py](../../src/thesis/benchmarks/case2_candidate.py):
  `parse_case2_candidate(mapping_or_json)` restituisce `Case2Candidate` immutabile;
  `to_dict()`, `to_json()` e `sha256` producono copie/serializzazione canonica.
  JSON con chiavi duplicate, valori non finiti, tipi errati o chiavi inattese
  viene rifiutato con `CandidateValidationError` e codice/path stabile.
  L'ordine dei batch resta significativo; gli ID nel batch simultaneo vengono
  ordinati, senza trasformarlo in sequenza seriale. Nessun wrap dello yaw.
- [case2_domain.py](../../src/thesis/benchmarks/case2_domain.py):
  `load_case2_domain_definition()` legge le fonti esistenti;
  `validate_case2_candidate(value, definition=None)` cattura gli errori candidato
  e restituisce failure reasons/details serializzabili, senza importare PyBullet.

Le dimensioni delle source e della fixture provengono dalla scena statica v1,
le cui risorse restano geometricamente valide nella v2. Per il solo footprint
source_P6 si applica il massimo con `BASE_DIMENSIONS_M`, come nel builder v2.
Il modulo del supporto importa il backend fisico: il preflight legge invece la
sola assegnazione letterale di quella costante via AST, senza eseguire codice.
Se la costante non e' piu' letterale, fallisce come configurazione indisponibile;
non la sostituisce con un numero copiato. Gli hash delle fonti sono registrati.

Le basi sono ora incluse tramite
[case2_base_footprints.py](../../src/thesis/benchmarks/case2_base_footprints.py),
con policy `case2_mounting_collision_projection_v1`, frame e margini documentati
in [base_footprint_domain_v1.md](base_footprint_domain_v1.md). Sono disponibili
contenimento dei footprint delle dieci risorse e tutte le 45 coppie distinte.
Si applicano pose/yaw e offset locali effettivi, senza rounding o epsilon.

Il risultato resta **`case2_candidate_validation_v1`**, non un evaluator fisico.
Con fonti complete e candidato strutturalmente valido: `validation_complete=true`
e `in_domain` booleano; `candidate_valid=true` e `status=valid` soltanto se tutti
i controlli economici passano. Un errore geometrico noto da' `in_domain=false`.
La completezza non significa assenza di collisioni dei bracci o motion feasibility.

Una base non ricavabile in modo affidabile viene omessa dalla geometria, con
`base_footprint_unavailable` e motivo in `deferred_checks`: senza errori noti
`in_domain=null`, `validation_complete=false`, `status=valid_for_implemented_checks`.
Se intanto un controllo disponibile rifiuta il candidato, `in_domain=false`
resta definitivo, ma la validazione geometrica completa rimane false. Errori
nelle altre fonti obbligatorie danno `configuration_error`. Errori strutturali
rifiutano subito senza pretendere di avere eseguito la geometria.

`base_footprint_provenance` riporta fonte, policy, frame, bounds, rettangoli,
margin policy e hash; l'output include anche gli hash nell'identita' del dominio.
Non viene emesso `motion_feasible`. Tutte le allocation accettate, compresa
P6->Fanuc, restano `physical_status=not_run`.

Non sono implementati sampling/crossover/mutation, `Case2Problem.evaluate`,
capability fisica, IK, moto, tempi, makespan, area o optimizer. Si riusano solo
la forma candidate separata dalla valutazione, JSON canonico e i predicati
geometrici puri Case 1, senza modificare Caso 1 o le fonti Case 2.


## 10. Prima orchestrazione evaluator con motion interface iniettata

[case2_evaluator.py](../../src/thesis/benchmarks/case2_evaluator.py) implementa:

- `evaluate_case2_candidate(candidate, *, motion_validator=None, definition=None)`;
- `Case2Evaluator(motion_validator=..., definition=...).evaluate(candidate)`;
- protocollo `BatchMotionValidator.validate_batch(request)`.

Il preflight esistente viene eseguito prima di ogni accesso all'interfaccia
motion. Un rifiuto noto (`in_domain=false`) produce `domain_rejected` con gli
stessi failure reasons, anche se altri controlli sono incompleti. Senza un
rifiuto noto, `validation_complete=false` produce il distinto `domain_incomplete`.
Errori della definizione mantengono `configuration_error`. Nessuno di questi
casi chiama il validator, importa PyBullet o istanzia un backend fisico.

Per candidati nel dominio, il task descriptor contiene ID/pezzo, robot,
variante grasp, risorsa e posa XY/yaw della base e della source, fixture e stato
HOME iniziale/finale. La request include inoltre layout completo, inventario
prima del batch, robot inattivi, attesa alla barriera, release policy e controlli
richiesti. Il primo inventario ha solo P0 installato; il successivo viene
inoltrato soltanto dopo il PASS di tutti i controlli del batch precedente.
Non vengono ancora risolti frame world fisici o traiettorie.

Un batch parallelo viene inoltrato in **una sola chiamata** con
`execution_mode=concurrent` e tutti i suoi task. Nessun loop di chiamate per
singolo task trasforma il batch in seriale. L'interfaccia deve occuparsi del
controllo temporale congiunto e delle attese dei robot inattivi e di quelli che
finiscono prima. La seguente e' la forma minima della risposta per il batch
nominale concorrente P3/P4:

```python
{
    "tasks": {"P3": {"status": "pass"}, "P4": {"status": "pass"}},
    "waits": {"status": "pass"},
    "temporal": {"status": "pass"},
}
```

Ogni check usa `pass`, `collision`, `path_search_exhausted`,
`geometry_unresolved` oppure `not_run`. Tutti i task richiesti e i check globali
waits/temporal sono obbligatori, anche per batch con un solo task. Collisione
richiede `evidence` non vuoto con il witness riportato dal validator. Queste
classificazioni restano separate: nessuna ricerca esaurita o geometria
indeterminata diventa automaticamente una collisione accertata.

Il primo batch con uno o piu' esiti non-pass interrompe il dispatch: tutte le
cause del batch sono conservate, i task successivi restano `not_run` con
`blocked_by`. Il riassunto distingue `motion_collision_detected`,
`path_search_exhausted`, `geometry_unresolved`, `motion_checks_not_run`.
Con piu' cause il riassunto privilegia un witness di collisione, poi ricerca
esaurita, poi geometria irrisolta; i dettagli conservano tutti gli esiti per
scope/task. Un witness riguarda il tentativo verificato, non prova che ogni
percorso possibile sia in collisione. Eccezioni backend diventano
`motion_validator_error`; risposte mancanti, malformate o non finite diventano
`invalid_motion_validation_result`, senza proseguire coi batch successivi.

Il risultato ha schema `case2_evaluation_v1` e
`implementation_scope=orchestration_only`, mantiene le convenzioni Case 1
`in_domain`, `motion_feasible`, `failure_reasons`, risultati e obiettivo null
quando non stabilito. Questa versione **non emette mai motion_feasible=true**:
non esiste ancora un adapter fisico di produzione e un certificato finale
che copra tutti i task, trasferimenti, attese e interazioni temporali.

Senza interfaccia: `motion_validator_not_connected`. Con tutti i check fake
passati: `motion_validation_status=interface_checks_passed`,
`evaluation_status=not_established`, `physical_validation_not_certified`.
Un eventuale flag motion_feasible nella risposta iniettata non e' autorita'
per il risultato globale. Le risposte sono diagnostica dell'interfaccia, non
prove di feasibility fisica. `physical_validation_status=not_connected` resta
esplicito; `makespan_s`, tempi, area, ranking e normalizzazioni restano null.
Solo il numero effettivo di chiamate batch viene contato, senza durate inventate.

[Test evaluator](../../tests/test_case2_evaluator.py): fake validator per ordine,
parallelismo atomico, layout/allocation espliciti, inventario, stop sui fallimenti,
attese/temporale obbligatori, risposte malformate, output JSON finito e divieto
in processo pulito di importare backend PyBullet/CAD. Nessuna simulazione o
modifica a Caso 1, optimizer o validator fisici viene eseguita da questi test.
