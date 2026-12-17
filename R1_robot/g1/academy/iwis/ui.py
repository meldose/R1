"""IWIS inspector sections, overlay and script, injected into the G1 Dashboard V4 page.

The V4 page (chat left, perception centre, inspector right) stays complete; IWIS adds its
sections at the top of the inspector and a status line / tray marker labels on the main view.
Everything calls /api/iwis/* (session-protected like every dashboard route).
"""
from __future__ import annotations

TITLE = "IWIS Studie · G1"

CSS = r"""
.iw-badge{display:inline-block;padding:1px 7px;border-radius:8px;font-size:11px;font-weight:700;border:1px solid var(--line);white-space:nowrap}
.iw-ok{background:color-mix(in srgb,var(--ok) 22%,transparent);color:var(--ok)}
.iw-warn{background:color-mix(in srgb,var(--warn) 22%,transparent);color:var(--warn)}
.iw-err{background:color-mix(in srgb,var(--err) 22%,transparent);color:var(--err)}
.iw-muted{opacity:.7}
.iw-kv{display:grid;grid-template-columns:max-content 1fr;gap:3px 10px;font-size:12.5px}
.iw-kv>div:nth-child(odd){color:var(--muted,#94a3b8)}
.iw-row{display:flex;flex-wrap:wrap;gap:6px;align-items:center;margin:6px 0}
.iw-row input,.iw-row select{padding:3px 6px;font-size:12px;max-width:100%}
.iw-row input[type=number]{width:64px}
.iw-table{width:100%;border-collapse:collapse;font-size:12px}
.iw-table td,.iw-table th{border-bottom:1px solid var(--line);padding:3px 4px;text-align:left;vertical-align:top}
.iw-scroll{overflow-x:auto;max-height:340px;overflow-y:auto}
.iw-tray{display:grid;grid-template-columns:repeat(8,minmax(0,1fr));gap:3px;margin:4px 0 8px}
.iw-cell{border:1px solid var(--line);border-radius:5px;font-size:10.5px;text-align:center;padding:3px 0;cursor:pointer;user-select:none;line-height:1.15}
.iw-cell.sel{outline:2px solid var(--accent,#ec4899)}
.iw-s-UNKNOWN{background:repeating-linear-gradient(45deg,transparent 0 4px,rgba(148,163,184,.18) 4px 8px)}
.iw-s-EMPTY{opacity:.55}
.iw-s-OCCUPIED{background:color-mix(in srgb,#38bdf8 35%,transparent)}
.iw-s-RESERVED{background:color-mix(in srgb,#facc15 30%,transparent)}
.iw-s-IN_PROCESS{background:color-mix(in srgb,#f97316 40%,transparent)}
.iw-s-PROCESSED{background:color-mix(in srgb,#4ade80 30%,transparent)}
.iw-s-FAILED{background:color-mix(in srgb,#ef4444 40%,transparent)}
.iw-events{max-height:220px;overflow:auto;font-size:11.5px;font-family:ui-monospace,monospace}
.iw-events div{border-bottom:1px solid var(--line);padding:2px 0;overflow-wrap:anywhere}
.iw-big{font-size:17px;font-weight:700;margin:2px 0 6px}
.iw-note{font-size:11.5px;margin:4px 0}
textarea.iw-json{width:100%;min-height:70px;font-family:ui-monospace,monospace;font-size:11.5px}
"""

SECTIONS = r"""
      <details class="sec" data-sec="iwis-process" open><summary>IWIS · Process<span class="tag" id="iw-mode-tag"></span></summary><div class="sec-body">
        <div id="iw-blockers"></div>
        <div class="iw-row"><label class="small">Mode <select id="iw-mode"></select></label><span class="small muted" id="iw-domain"></span></div>
        <div class="iw-big" id="iw-headline">—</div>
        <div class="iw-kv" id="iw-overview"></div>
        <div class="iw-row">
          <button class="btn sm primary" data-iw-run="iwis_run_cycle">Run cycle</button>
          <button class="btn sm" data-iw-run="iwis_run_tray">Run tray</button>
          <button class="btn sm" data-iw-ctl="iwis_pause">Pause</button>
          <button class="btn sm" data-iw-ctl="iwis_resume">Resume</button>
          <button class="btn sm danger" data-iw-ctl="iwis_stop">Stop</button>
          <button class="btn sm ghost" data-iw-ctl="iwis_acknowledge_faults">Acknowledge fault</button></div>
        <div id="iw-verify"></div>
        <p class="iw-note muted">Stop is a software cancellation, not an emergency stop. The machine's light barriers and safety systems stay independent.</p>
      </div></details>
      <details class="sec" data-sec="iwis-skills"><summary>IWIS · Skills<span class="tag" id="iw-skill-tag"></span></summary><div class="sec-body">
        <div class="iw-row small"><label>slot <input type="number" id="iw-p-slot" min="1" max="40" placeholder="auto"></label>
          <label>hand <select id="iw-p-hand"><option value="">default</option><option>right</option><option>left</option></select></label>
          <label>side <select id="iw-p-side"><option>input</option><option>output</option></select></label>
          <label>pose <select id="iw-p-pose"></select></label>
          <label>grasp <select id="iw-p-grasp"><option>pinch_two_finger</option><option>power</option></select></label></div>
        <div class="iw-scroll"><table class="iw-table" id="iw-skills"></table></div>
        <p class="iw-note muted">Status per target: simulation / physical. Physical skills run only when READY_FOR_TEST or VALIDATED, in STEP (single skills) or AUTOMATIC (validated workflows) mode, after confirmation.</p>
      </div></details>
      <details class="sec" data-sec="iwis-trays"><summary>IWIS · Trays<span class="tag" id="iw-tray-tag"></span></summary><div class="sec-body">
        <div id="iw-trays"></div>
        <div class="iw-row small"><span>selected <b id="iw-sel">none</b></span>
          <select id="iw-slot-state"><option>OCCUPIED</option><option>EMPTY</option><option>UNKNOWN</option><option>FAILED</option><option>PROCESSED</option></select>
          <select id="iw-slot-variant"><option value="">variant —</option><option>left</option><option>right</option><option value="unknown">unknown</option></select>
          <button class="btn sm" id="iw-slot-set">Set (operator)</button><button class="btn sm ghost" id="iw-slot-clear">Clear selection</button></div>
        <details><summary class="small">Tray layout (uncalibrated until set)</summary>
          <div class="iw-row small"><select id="iw-lay-side"><option>input</option><option>output</option></select>
            rows <input type="number" id="iw-lay-rows" min="1" max="40"> cols <input type="number" id="iw-lay-cols" min="1" max="40">
            <select id="iw-lay-order"><option>row_major</option><option>column_major</option></select></div>
          <div class="iw-row small">pitch x <input type="number" step="0.1" id="iw-lay-px"> y <input type="number" step="0.1" id="iw-lay-py"> mm ·
            slot 1 at x <input type="number" step="0.1" id="iw-lay-ox"> y <input type="number" step="0.1" id="iw-lay-oy"> z <input type="number" step="0.1" id="iw-lay-oz"> mm
            <button class="btn sm" id="iw-lay-save">Save layout</button></div>
          <p class="iw-note muted">Measured values only. Slot coordinates are relative to the tray frame (Calibration).</p></details>
      </div></details>
      <details class="sec" data-sec="iwis-machine"><summary>IWIS · Machine<span class="tag" id="iw-mach-tag"></span></summary><div class="sec-body">
        <div class="iw-kv" id="iw-machine"></div>
        <div class="iw-row small" id="iw-mach-backend-row">Physical backend <select id="iw-mach-backend"></select></div>
        <div id="iw-mach-operator" class="hidden"><div class="small muted">Operator report (what the machine shows):</div>
          <div class="iw-row" id="iw-mach-op-btns"></div>
          <div class="iw-row small"><label><input type="checkbox" id="iw-op-start"> start permitted</label><label><input type="checkbox" id="iw-op-access"> access permitted</label><label><input type="checkbox" id="iw-op-clear"> workspace clear</label></div></div>
        <div id="iw-sim-box"><div class="section-title">Simulation scenario &amp; fault injection</div>
          <div class="iw-row small">next results <input id="iw-sim-results" placeholder="OK,NIO,..." style="width:120px"> default
            <select id="iw-sim-default"><option>OK</option><option>NIO</option></select><button class="btn sm" id="iw-sim-apply">Apply</button></div>
          <div class="iw-row small" id="iw-sim-flags"></div>
          <div class="iw-row small" id="iw-sim-faults"></div>
          <div class="iw-row small">missing slots <input id="iw-sim-missing" placeholder="e.g. 3,7" style="width:90px"><button class="btn sm" id="iw-sim-missing-set">Set</button>
            <select id="iw-sim-pattern"><option>alternate</option><option>left</option><option>right</option><option>random</option></select>
            <button class="btn sm" id="iw-sim-reset">Reset simulation</button><button class="btn sm ghost" id="iw-sim-clear">Clear machine block</button></div></div>
      </div></details>
      <details class="sec" data-sec="iwis-calib"><summary>IWIS · Calibration<span class="tag" id="iw-cal-tag"></span></summary><div class="sec-body">
        <div class="iw-scroll"><table class="iw-table" id="iw-frames"></table></div>
        <div class="iw-row small"><select id="iw-fr-name"></select> xyz <input id="iw-fr-xyz" placeholder="x,y,z m" style="width:110px"> rpy <input id="iw-fr-rpy" placeholder="r,p,y deg" style="width:100px">
          <button class="btn sm" id="iw-fr-set">Set manually</button><button class="btn sm" id="iw-fr-tcp">From TCP (teach)</button><button class="btn sm ghost" id="iw-fr-clear">Clear</button></div>
        <details><summary class="small">Parameters (uncalibrated until measured)</summary><div class="iw-scroll"><table class="iw-table" id="iw-params"></table></div></details>
        <details><summary class="small">Tray ArUco markers</summary>
          <div class="iw-row small"><select id="iw-mk-tray"><option>input_tray</option><option>output_tray</option></select> pattern <select id="iw-mk-pattern"></select></div>
          <textarea class="iw-json" id="iw-mk-poses" placeholder='{"0":[0.02,0.02,0], "1":[0.58,0.02,0]}  marker id -> centre in the tray frame (m)'></textarea>
          <div class="iw-row"><button class="btn sm" id="iw-mk-save">Save markers</button><button class="btn sm" data-iw-run="iwis_detect_tray">Detect tray</button></div></details>
      </div></details>
      <details class="sec" data-sec="iwis-teach"><summary>IWIS · Teach &amp; replay<span class="tag" id="iw-teach-tag"></span></summary><div class="sec-body">
        <p class="iw-note muted">Move the arm with the existing Teleop &amp; IK / WBC controls (or by hand in a released mode), then record. Recording needs TEACH mode on the robot; in SIMULATION poses are marked simulated and can never be released.</p>
        <div class="iw-row small">arm <select id="iw-t-arm"><option>right</option><option>left</option></select>
          pose <select id="iw-t-pose"></select> or <input id="iw-t-custom" placeholder="custom_name" style="width:110px">
          <input id="iw-t-note" placeholder="note" style="width:120px"><button class="btn sm primary" id="iw-t-record">Record pose</button></div>
        <div class="iw-row small">hand configuration <input id="iw-h-name" value="pinch_two_finger" style="width:130px"><button class="btn sm" id="iw-h-record">Record hand</button><span id="iw-h-list" class="muted"></span></div>
        <div class="iw-scroll"><table class="iw-table" id="iw-poses"></table></div>
        <div class="section-title">Trajectories</div>
        <div class="iw-scroll"><table class="iw-table" id="iw-trajs"></table></div>
        <details><summary class="small">New / edit trajectory</summary>
          <div class="iw-row small">name <input id="iw-tr-name" style="width:110px"> arm <select id="iw-tr-arm"><option value="">—</option><option>right</option><option>left</option></select> start pose <input id="iw-tr-start" style="width:100px"></div>
          <textarea class="iw-json" id="iw-tr-steps" placeholder='[{"type":"pose","pose":"pick_pregrasp","duration_s":4},{"type":"hand","action":"grasp"}]'></textarea>
          <div class="iw-row"><button class="btn sm" id="iw-tr-save">Save trajectory (DRAFT)</button></div></details>
      </div></details>
      <details class="sec" data-sec="iwis-log"><summary>IWIS · Events &amp; logs</summary><div class="sec-body">
        <div class="iw-kv" id="iw-stats"></div>
        <div class="iw-row small">export <select id="iw-log-domain"><option>simulation</option><option>physical</option></select>
          <label><input type="checkbox" id="iw-log-session" checked> this session</label>
          <button class="btn sm" data-iw-export="json">JSON</button><button class="btn sm" data-iw-export="csv">CSV</button></div>
        <div class="iw-events" id="iw-events"></div>
      </div></details>
      <details class="sec" data-sec="iwis-settings"><summary>IWIS · Settings</summary><div class="sec-body"><div id="iw-settings"></div></div></details>
"""

JS = r"""
/* ================= IWIS ================= */
let IW=null,IWSKILLS=[],IWTEACH=null,IWCAL=null,iwSel={side:null,slots:new Set()},iwKeys={};
const iwBadge=(t,c)=>h('span',{class:'iw-badge '+(c||'')},t);
const IW_STATUS_CLS={VALIDATED:'iw-ok',READY_FOR_TEST:'iw-warn',SIMULATION_ONLY:'iw-ok',REQUIRES_CALIBRATION:'iw-err',NOT_IMPLEMENTED:'iw-muted'};
const IW_PROC_CLS={FAULT:'iw-err',CANCELLED:'iw-warn',CANCELLING:'iw-warn',PAUSED:'iw-warn',COMPLETED:'iw-ok',IDLE:''};
const iwf=(v,d=1)=>v==null||!isFinite(v)?'—':Number(v).toFixed(d);
function iwKey(k,v){const s=JSON.stringify(v);if(iwKeys[k]===s)return false;iwKeys[k]=s;return true;}
function iwBusyIn(id){const el=document.getElementById(id);return el&&el.contains(document.activeElement);}
async function iwCall(path,body){try{const j=await api(path,body);if(j&&j.message)toast(j.message,j.ok===false?'err':'ok');iwPoll();return j;}catch(e){toast(e.message,'err');}}
function iwParams(spec){const p={};const g=id=>document.getElementById(id).value;
  if(spec.params.slot&&g('iw-p-slot'))p.slot=+g('iw-p-slot');if(spec.params.input_slot&&g('iw-p-slot'))p.input_slot=+g('iw-p-slot');
  if(spec.params.hand&&g('iw-p-hand'))p.hand=g('iw-p-hand');if(spec.params.side)p.side=g('iw-p-side');
  if(spec.params.pose_name)p.pose_name=g('iw-p-pose');if(spec.params.grasp_type)p.grasp_type=g('iw-p-grasp');return p;}
async function iwRun(name,params){const spec=IWSKILLS.find(s=>s.name===name)||{params:{},needs_confirmation:false};params=params||iwParams(spec);
  let confirmed=false;if(spec.needs_confirmation){if(!await confirmDialog('Run '+name+' on the robot?',`${name} ${JSON.stringify(params)} - the PHYSICAL robot will move (${IW&&IW.app.mode} mode). Watch the workstation and keep the e-stop at hand.`,'Run'))return;confirmed=true;}
  try{const j=await api('/api/iwis/skill',{name,params,confirmed});toast(j.line||j.message,j.ok?'ok':'err');}catch(e){toast(e.message,'err');}iwPoll();}
async function iwCtl(name,params){let confirmed=false;
  if(name==='iwis_acknowledge_faults'){if(!await confirmDialog('Acknowledge faults?','Only after the workstation was checked: robot, connector and machine in a known, safe state.','Acknowledge'))return;confirmed=true;}
  if(name==='iwis_set_mode'&&params.mode!=='SIMULATION'){if(!await confirmDialog('Switch to '+params.mode+'?',params.mode+' allows physical robot commands (each motion asks for confirmation).','Switch'))return;confirmed=true;}
  try{const j=await api('/api/iwis/skill',{name,params:params||{},confirmed});toast(j.message||j.line,j.ok?'ok':'err');}catch(e){toast(e.message,'err');}iwPoll();}
document.querySelectorAll('[data-iw-run]').forEach(b=>b.onclick=()=>iwRun(b.dataset.iwRun));
document.querySelectorAll('[data-iw-ctl]').forEach(b=>b.onclick=()=>iwCtl(b.dataset.iwCtl));
$('#iw-mode').onchange=e=>iwCtl('iwis_set_mode',{mode:e.target.value});

function iwRenderProcess(s){const st=s.state,app=s.app,m=s.machine.status||{};
  $('#iw-mode-tag').textContent=app.mode;
  const sel=$('#iw-mode');if(iwKey('modes',app.modes)){sel.innerHTML='';app.modes.forEach(x=>sel.append(h('option',{value:x},x)));}
  if(document.activeElement!==sel)sel.value=app.mode;
  $('#iw-domain').textContent=app.domain==='simulation'?'simulated workstation - nothing moves physically':(app.robot_connected?'physical robot':'no robot');
  const bl=$('#iw-blockers');if(iwKey('bl',app.blockers)){bl.innerHTML='';for(const b of app.blockers)bl.append(h('div',{class:'iw-note',style:'color:var(--warn)'},'⚠ '+b));}
  const hl=$('#iw-headline');hl.innerHTML='';hl.append(iwBadge(st.process,IW_PROC_CLS[st.process]||'iw-warn'),' ',st.active_skill||'');
  const hands=Object.entries(st.hands).map(([k,r])=>`${k}: ${r.holding==null?'empty':r.holding}${r.holding!=null&&r.holding!=='UNKNOWN'&&!r.holding_verified?' (unverified)':''}${r.grasp_type?' · '+r.grasp_type:''}`).join(' | ');
  const c=st.counters,t=st.timing,el=$('#iw-overview');el.innerHTML='';
  const row=(a,b,col)=>el.append(h('div',{},a),h('div',{class:'mono',style:col?`color:${col}`:''},b==null?'—':String(b)));
  row('input slot',st.input_slot);row('output slot',st.output_slot);row('hands',hands,hands.includes('UNKNOWN')?'var(--warn)':'');
  row('machine',`${st.machine.state} (${st.machine.source})${m.progress!=null?' · '+Math.round(m.progress*100)+'%':''}`,st.machine.state==='UNKNOWN'||st.machine.state==='BLOCKED'||st.machine.state==='FAULT'?'var(--err)':'');
  row('test result',st.machine.result);row('machine cycle',st.machine.cycle_elapsed_s!=null?iwf(st.machine.cycle_elapsed_s)+' s / nominal '+iwf(s.machine.nominal_test_time_s)+' s':null);
  row('completed',`${c.cycles_completed} (OK ${c.accepted} · NIO ${c.rejected})`);row('failed operations',c.failed_operations);row('interruptions',c.interruptions);
  row('avg cycle / handling',`${iwf(t.avg_cycle_s)} s / ${iwf(t.avg_handling_s)} s`);row('run time',t.run_elapsed_s!=null?iwf(t.run_elapsed_s)+' s':null);
  const cur=s.tasks.current;row('task',cur?`${cur.id} ${cur.name}${cur.running?(cur.paused?' (paused)':' (running)'):' · '+((cur.result||{}).outcome||'')}`:null);
  if(st.faults.length)row('FAULT',st.faults.map(f=>f.message).join(' | '),'var(--err)');else if(st.last_error)row('last error',st.last_error.message,'var(--warn)');
  if(s.automatic_readiness&&s.automatic_readiness.length&&app.physical_possible)row('automatic',`not available (${s.automatic_readiness.length} open items)`);
  const v=$('#iw-verify');v.innerHTML='';
  if(st.unknowns.length){v.append(h('div',{class:'iw-note',style:'color:var(--warn)'},'Needs verification: '+st.unknowns.join(', ')));
    const r=h('div',{class:'iw-row'});
    if(app.domain==='simulation')r.append(h('button',{class:'btn sm',onclick:()=>iwCall('/api/iwis/verify',{item:'sim_resense'})},'Re-sense (simulation)'));
    else for(const hand of ['left','right'])if(st.hands[hand].holding==='UNKNOWN')r.append(h('button',{class:'btn sm',onclick:async()=>{if(await confirmDialog('Verify hand',`Confirm that the ${hand} hand is EMPTY (look at it).`,'It is empty'))iwCall('/api/iwis/verify',{item:'hand',hand,holding:'empty'});}},`${hand} hand is empty`));
    v.append(r);}
  if(app.domain==='physical'){const held=Object.entries(st.hands).filter(([k,r])=>r.holding&&r.holding!=='UNKNOWN');
    for(const[hand]of held)v.append(h('button',{class:'btn sm ghost',onclick:async()=>{if(await confirmDialog('Confirm orientation',`Confirm that the connector in the ${hand} hand has its pins pointing up.`,'Pins are up'))iwCall('/api/iwis/verify',{item:'orientation',hand});}},`${hand}: pins up (operator)`));}
}
function iwRenderSkills(){if(iwBusyIn('iw-skills'))return;const tb=$('#iw-skills');if(!iwKey('skills',IWSKILLS.map(s=>[s.name,s.status_sim,s.status_physical,s.available_now,s.needs_confirmation])))return;
  tb.innerHTML='';tb.append(h('tr',{},h('th',{},'skill'),h('th',{},'sim'),h('th',{},'physical'),h('th',{},'')));
  let ready=0;
  for(const s of IWSKILLS){if(s.kind==='read'||s.kind==='control')continue;if(['READY_FOR_TEST','VALIDATED'].includes(s.status_physical))ready++;
    tb.append(h('tr',{},h('td',{title:s.description},h('b',{class:'mono'},s.name.replace('iwis_','')),h('div',{class:'muted',style:'font-size:11px'},s.description)),
      h('td',{},iwBadge(s.status_sim.replace('SIMULATION_ONLY','SIM'),IW_STATUS_CLS[s.status_sim])),
      h('td',{title:s.status_physical_reason},iwBadge(s.status_physical,IW_STATUS_CLS[s.status_physical]),h('div',{class:'muted',style:'font-size:10.5px;max-width:180px;overflow-wrap:anywhere'},s.status_physical_reason||'')),
      h('td',{},h('button',{class:'btn sm'+(s.available_now?'':' ghost'),title:s.available_now?'':'not available now (mode, state or status)',onclick:()=>iwRun(s.name)},'Run'))));}
  $('#iw-skill-tag').textContent=`${ready} physically ready`;}
function iwTray(side,t){const wrap=h('div',{});wrap.append(h('div',{class:'small'},h('b',{},side+' tray '),`${t.counts.OCCUPIED} occupied · ${t.counts.EMPTY} empty · ${t.counts.UNKNOWN} unknown${t.layout_calibrated?'':' · layout uncalibrated'}`));
  const g=h('div',{class:'iw-tray'});
  for(const sl of t.slots){const c=h('div',{class:`iw-cell iw-s-${sl.state}${iwSel.side===side&&iwSel.slots.has(sl.index)?' sel':''}`,title:`${side} ${sl.index}: ${sl.state}${sl.variant?' · '+sl.variant:''}${sl.result?' · '+sl.result:''}${sl.verified_by?' · '+sl.verified_by:''}${sl.note?' · '+sl.note:''}`,
      onclick:()=>{if(iwSel.side!==side){iwSel={side,slots:new Set()};}iwSel.slots.has(sl.index)?iwSel.slots.delete(sl.index):iwSel.slots.add(sl.index);iwKeys.trays='';iwRenderTrays(IW);}},
      String(sl.index),h('div',{},sl.variant?sl.variant[0].toUpperCase():(sl.result||'')));g.append(c);}
  wrap.append(g);return wrap;}
function iwRenderTrays(s){if(!s||!iwKey('trays',[s.trays,[...iwSel.slots],iwSel.side]))return;const el=$('#iw-trays');el.innerHTML='';el.append(iwTray('input',s.trays.input),iwTray('output',s.trays.output));
  $('#iw-sel').textContent=iwSel.side?`${iwSel.side} ${[...iwSel.slots].sort((a,b)=>a-b).join(',')||'—'}`:'none';
  $('#iw-tray-tag').textContent=`in ${s.trays.input.counts.OCCUPIED} · out ${s.trays.output.counts.OCCUPIED}`;}
$('#iw-slot-set').onclick=()=>{if(!iwSel.side||!iwSel.slots.size)return toast('Select slots first','err');
  iwCall('/api/iwis/tray',{action:'set_slot',side:iwSel.side,slots:[...iwSel.slots],state:$('#iw-slot-state').value,variant:$('#iw-slot-variant').value||null});};
$('#iw-slot-clear').onclick=()=>{iwSel={side:null,slots:new Set()};iwKeys.trays='';iwRenderTrays(IW);};
$('#iw-lay-save').onclick=()=>{const n=id=>{const v=$(id).value;return v===''?null:+v;};
  iwCall('/api/iwis/tray',{action:'set_layout',side:$('#iw-lay-side').value,kind:'grid',rows:n('#iw-lay-rows'),cols:n('#iw-lay-cols'),order:$('#iw-lay-order').value,
    pitch_x_mm:n('#iw-lay-px'),pitch_y_mm:n('#iw-lay-py'),origin_x_mm:n('#iw-lay-ox'),origin_y_mm:n('#iw-lay-oy'),slot_z_mm:n('#iw-lay-oz')});};

const IW_FLAGS=['never_complete','unknown_state','comm_failure','not_ready','no_permission','inconsistent'];
const IW_FAULTS=['grasp_fail','insert_fail','drop_in_transport','place_fail','button_miss','orient_fail'];
function iwRenderMachine(s){const m=s.machine,st=m.status||{},el=$('#iw-machine');el.innerHTML='';
  const row=(a,b)=>el.append(h('div',{},a),h('div',{class:'mono',style:'overflow-wrap:anywhere'},b==null?'—':String(b)));
  row('state',st.state);row('source',`${st.source||'—'}${st.validated?'':' (not validated)'}`);row('result',st.result);
  row('conditions',st.conditions?Object.entries(st.conditions).map(([k,v])=>`${k}: ${v==null?'?':v}`).join(', '):null);
  if(st.message)row('note',st.message);if(st.error)row('error',st.error);
  $('#iw-mach-tag').textContent=st.state||'';
  const phys=s.app.domain==='physical';$('#iw-mach-backend-row').classList.toggle('hidden',!s.app.physical_possible);
  const bs=$('#iw-mach-backend');if(iwKey('mb',m.backends)){bs.innerHTML='';m.backends.forEach(b=>bs.append(h('option',{value:b},b)));}
  if(document.activeElement!==bs&&phys)bs.value=m.backend;
  $('#iw-mach-operator').classList.toggle('hidden',!(phys&&m.backend==='operator'));
  if(iwKey('opb',1)){const r=$('#iw-mach-op-btns');['READY','LOADED','RUNNING','COMPLETE_OK','COMPLETE_NIO','BLOCKED','FAULT','UNKNOWN'].forEach(x=>r.append(h('button',{class:'btn sm',onclick:()=>iwCall('/api/iwis/verify',{item:'machine',state:x,
    conditions:{start_permitted:$('#iw-op-start').checked,access_permitted:$('#iw-op-access').checked,workspace_clear:$('#iw-op-clear').checked}})},x)));}
  const sim=s.app.domain==='simulation'&&s.sim;$('#iw-sim-box').classList.toggle('hidden',!sim);
  if(sim&&iwKey('simflags',[s.sim.scenario,s.sim.world.faults])&&!iwBusyIn('iw-sim-box')){const fl=$('#iw-sim-flags');fl.innerHTML='';
    for(const k of IW_FLAGS)fl.append(h('label',{},h('input',{type:'checkbox',checked:!!s.sim.scenario[k],onchange:e=>iwCall('/api/iwis/machine',{action:'sim_scenario',[k]:e.target.checked})}),' '+k.replace(/_/g,' ')));
    const ff=$('#iw-sim-faults');ff.innerHTML='';
    for(const k of IW_FAULTS)ff.append(h('label',{title:'number of next operations that fail'},k.replace(/_/g,' ')+' ',h('input',{type:'number',min:0,max:20,value:s.sim.world.faults[k]||0,style:'width:44px',onchange:e=>iwCall('/api/iwis/machine',{action:'sim_scenario',[k]:+e.target.value})})));
    $('#iw-sim-results').placeholder=(s.sim.scenario.results||[]).join(',')||'OK,NIO,...';$('#iw-sim-default').value=s.sim.scenario.default_result;}}
$('#iw-mach-backend').onchange=e=>iwCall('/api/iwis/machine',{action:'set_backend',backend:e.target.value});
$('#iw-sim-apply').onclick=()=>iwCall('/api/iwis/machine',{action:'sim_scenario',results:$('#iw-sim-results').value.split(/[ ,;]+/).filter(Boolean),default_result:$('#iw-sim-default').value});
$('#iw-sim-missing-set').onclick=()=>iwCall('/api/iwis/machine',{action:'sim_scenario',missing_slots:$('#iw-sim-missing').value.split(/[ ,;]+/).filter(Boolean).map(Number)});
$('#iw-sim-reset').onclick=()=>iwCall('/api/iwis/machine',{action:'sim_reset',pattern:$('#iw-sim-pattern').value});
$('#iw-sim-clear').onclick=()=>iwCall('/api/iwis/machine',{action:'sim_clear_block'});

function iwRenderCal(){const c=IWCAL;if(!c||!iwKey('cal',c)||iwBusyIn('iw-frames'))return;
  const tb=$('#iw-frames');tb.innerHTML='';tb.append(h('tr',{},h('th',{},'frame'),h('th',{},'status'),h('th',{},'xyz (m) · rpy (°)'),h('th',{},'rev')));
  for(const f of c.frames)tb.append(h('tr',{},h('td',{class:'mono'},f.name),h('td',{},iwBadge(f.calibrated?(f.live?'live':'set'):'UNCALIBRATED',f.calibrated?'iw-ok':'iw-err'),h('div',{class:'muted',style:'font-size:10.5px'},f.source||'')),
    h('td',{class:'mono',style:'font-size:11px'},f.xyz?`${f.xyz.join(', ')} · ${f.rpy_deg.join(', ')}`:'—'),h('td',{},String(f.revision))));
  const fs=$('#iw-fr-name');if(!fs.options.length)c.frames.filter(f=>f.name!=='robot_base'&&!f.live).forEach(f=>fs.append(h('option',{},f.name)));
  const pt=$('#iw-params');pt.innerHTML='';
  for(const[k,p]of Object.entries(c.params)){const inp=h('input',{type:'number',step:'any',value:p.value==null?'':p.value,style:'width:80px',onchange:e=>iwCall('/api/iwis/calibration',{action:'set_param',key:k,value:e.target.value===''?null:+e.target.value})});
    pt.append(h('tr',{},h('td',{class:'mono',title:p.note||''},k),h('td',{},inp,' ',p.unit||''),h('td',{},iwBadge(p.calibrated?'set':'uncalibrated',p.calibrated?'iw-ok':'iw-err'))));}
  $('#iw-cal-tag').textContent=`rev ${c.revision} · ${c.missing_frames.length} frames · ${c.missing_params.length} params open`;}
async function iwLoadCal(){try{IWCAL=await api('/api/iwis/calibration');iwRenderCal();const cfg=await api('/api/v3/config');const ps=$('#iw-mk-pattern');
  if(iwKey('pat',cfg.patterns.map(p=>p.name))){ps.innerHTML='';ps.append(h('option',{value:''},'—'));cfg.patterns.forEach(p=>ps.append(h('option',{},p.name)));}
  const mk=(IWCAL.markers||{})[$('#iw-mk-tray').value]||{};if(document.activeElement!==ps)ps.value=mk.pattern||'';if(document.activeElement!==$('#iw-mk-poses')&&!$('#iw-mk-poses').value)$('#iw-mk-poses').value=JSON.stringify(mk.marker_poses||{});}catch(e){}}
const iw3=s=>s.split(/[ ,;]+/).filter(Boolean).map(Number);
$('#iw-fr-set').onclick=()=>iwCall('/api/iwis/calibration',{action:'set_frame',name:$('#iw-fr-name').value,xyz:iw3($('#iw-fr-xyz').value),rpy_deg:iw3($('#iw-fr-rpy').value)}).then(iwLoadCal);
$('#iw-fr-tcp').onclick=async()=>{if(await confirmDialog('Teach frame from TCP',`Store the current ${$('#iw-t-arm').value} TCP pose as frame ${$('#iw-fr-name').value}? Trajectories that depend on it are invalidated.`,'Store'))iwCall('/api/iwis/calibration',{action:'frame_from_tcp',name:$('#iw-fr-name').value,arm:$('#iw-t-arm').value}).then(iwLoadCal);};
$('#iw-fr-clear').onclick=async()=>{if(await confirmDialog('Clear frame',`Clear ${$('#iw-fr-name').value}? Trajectories depending on it are invalidated.`,'Clear'))iwCall('/api/iwis/calibration',{action:'set_frame',name:$('#iw-fr-name').value,clear:true}).then(iwLoadCal);};
$('#iw-mk-tray').onchange=()=>{$('#iw-mk-poses').value='';iwKeys.pat='';iwLoadCal();};
$('#iw-mk-save').onclick=()=>{let poses;try{poses=JSON.parse($('#iw-mk-poses').value||'{}');}catch(e){return toast('marker poses: invalid JSON','err');}
  iwCall('/api/iwis/calibration',{action:'set_markers',tray:$('#iw-mk-tray').value,pattern:$('#iw-mk-pattern').value||null,marker_poses:poses}).then(iwLoadCal);};

function iwRenderTeach(){const t=IWTEACH;if(!t||!iwKey('teach',t)||iwBusyIn('iw-poses')||iwBusyIn('iw-trajs'))return;
  const ps=$('#iw-t-pose'),pp=$('#iw-p-pose');const keep=ps.value,keep2=pp.value;ps.innerHTML='';pp.innerHTML='';
  for(const p of t.poses){ps.append(h('option',{value:p.name},p.name+(p.taught?' ✓':'')));if(p.taught)pp.append(h('option',{},p.name));}
  if(keep)ps.value=keep;if(keep2)pp.value=keep2;
  const tb=$('#iw-poses');tb.innerHTML='';tb.append(h('tr',{},h('th',{},'pose'),h('th',{},'status'),h('th',{},'details'),h('th',{},'')));
  for(const p of t.poses){if(!p.taught){tb.append(h('tr',{class:'iw-muted'},h('td',{class:'mono'},p.name),h('td',{},iwBadge('not taught','iw-err')),h('td',{class:'small'},p.reference_frame?'frame '+p.reference_frame:''),h('td',{})));continue;}
    const sel=h('select',{onchange:e=>iwCall('/api/iwis/teach',{action:'update_pose',name:p.name,validation:e.target.value})},...['DRAFT','READY_FOR_TEST','VALIDATED'].map(v=>h('option',{value:v,selected:v===p.validation},v)));
    const fm=h('label',{class:'small',title:'operator statement: a direct joint move to this pose from the working area is collision-free'},h('input',{type:'checkbox',checked:!!(p.constraints||{}).free_move,onchange:e=>iwCall('/api/iwis/teach',{action:'update_pose',name:p.name,free_move:e.target.checked})}),' direct move');
    tb.append(h('tr',{},h('td',{class:'mono'},p.name),h('td',{},iwBadge(p.validation,p.validation==='VALIDATED'?'iw-ok':p.validation==='READY_FOR_TEST'?'iw-warn':'iw-err'),h('div',{},sel)),
      h('td',{class:'small'},`${p.arm} arm · ${p.source} · ${p.recorded}${p.tcp&&p.tcp.xyz?' · tcp '+p.tcp.xyz.map(v=>v.toFixed(3)).join(','):''}${p.reference_frame?' · '+p.reference_frame+' rev '+p.frame_revision:''}`,h('div',{},fm)),
      h('td',{},h('button',{class:'btn sm danger',onclick:async()=>{if(await confirmDialog('Delete pose',`Delete ${p.name}? Trajectories using it go back to DRAFT.`,'Delete'))iwCall('/api/iwis/teach',{action:'delete_pose',name:p.name}).then(iwLoadTeach);}},'×'))));}
  $('#iw-h-list').textContent=t.hand_configs.map(c=>`${c.hand_type}:${c.side}:${c.name} (${c.source})`).join(' · ')||'none recorded';
  const tt=$('#iw-trajs');tt.innerHTML='';tt.append(h('tr',{},h('th',{},'trajectory'),h('th',{},'status'),h('th',{},'steps'),h('th',{},'')));
  for(const tr of t.trajectories){const sel=h('select',{onchange:e=>iwCall('/api/iwis/teach',{action:'set_trajectory_validation',name:tr.name,validation:e.target.value}).then(iwLoadTeach)},...['DRAFT','READY_FOR_TEST','VALIDATED'].map(v=>h('option',{value:v,selected:v===tr.validation},v)));
    tt.append(h('tr',{},h('td',{class:'mono'},tr.name,h('div',{class:'muted',style:'font-size:10.5px'},`frames ${tr.frames.join(',')||'—'} · start ${tr.start_pose||'—'} · tests ${tr.test_runs_ok} ok / ${tr.test_runs_failed} failed`)),
      h('td',{},iwBadge(tr.validation,tr.validation==='VALIDATED'?'iw-ok':tr.validation==='READY_FOR_TEST'?'iw-warn':'iw-err'),h('div',{},sel)),
      h('td',{class:'small'},tr.steps.map(s=>s.type==='pose'?s.pose:'['+s.action+']').join(' → '),tr.problems.length?h('div',{style:'color:var(--err);font-size:10.5px'},tr.problems.join('; ')):''),
      h('td',{},h('button',{class:'btn sm ghost',title:'edit',onclick:()=>{$('#iw-tr-name').value=tr.name;$('#iw-tr-arm').value=tr.arm||'';$('#iw-tr-start').value=tr.start_pose||'';$('#iw-tr-steps').value=JSON.stringify(tr.steps);}},'✎'))));}
  const taught=t.poses.filter(p=>p.taught).length;$('#iw-teach-tag').textContent=`${taught}/${t.standard_poses.length} poses`;}
async function iwLoadTeach(){try{IWTEACH=await api('/api/iwis/teach');iwRenderTeach();}catch(e){}}
$('#iw-t-record').onclick=async()=>{const name=$('#iw-t-custom').value.trim()||$('#iw-t-pose').value;const ex=IWTEACH&&IWTEACH.poses.find(p=>p.name===name&&p.taught);
  if(ex&&!await confirmDialog('Re-teach pose',`Overwrite ${name}? Trajectories using it go back to DRAFT.`,'Overwrite'))return;
  iwCall('/api/iwis/teach',{action:'record_pose',name,arm:$('#iw-t-arm').value,note:$('#iw-t-note').value}).then(iwLoadTeach);};
$('#iw-h-record').onclick=()=>iwCall('/api/iwis/teach',{action:'record_hand_config',name:$('#iw-h-name').value.trim(),hand:$('#iw-t-arm').value}).then(iwLoadTeach);
$('#iw-tr-save').onclick=()=>{let steps;try{steps=JSON.parse($('#iw-tr-steps').value);}catch(e){return toast('steps: invalid JSON','err');}
  iwCall('/api/iwis/teach',{action:'save_trajectory',name:$('#iw-tr-name').value.trim(),arm:$('#iw-tr-arm').value||null,start_pose:$('#iw-tr-start').value.trim()||null,steps}).then(iwLoadTeach);};

function iwRenderLog(s){if(s.stats&&iwKey('stats',s.stats)){const el=$('#iw-stats');el.innerHTML='';const st=s.stats;
    const row=(a,b)=>el.append(h('div',{},a),h('div',{class:'mono'},b==null?'—':String(b)));
    row('log domain',st.domain+' (this session)');row('cycles',`${st.cycles_completed} ok / ${st.cycles_failed} failed${st.success_rate!=null?' · '+Math.round(st.success_rate*100)+'%':''}`);
    row('grasps',`${st.grasps_ok} ok / ${st.grasps_failed} failed`);row('insertions',`${st.insertions_ok} ok / ${st.insertions_failed} failed`);
    row('results',`OK ${st.accepted} · NIO ${st.rejected}`);row('interruptions',st.interruptions);row('manual interventions',st.manual_interventions);
    row('avg cycle / handling / machine',`${iwf(st.avg_cycle_s)} / ${iwf(st.avg_handling_s)} / ${iwf(st.avg_machine_s)} s`);}
  if(s.events&&iwKey('ev',s.events.length?s.events[s.events.length-1].t:0)){const el=$('#iw-events');el.innerHTML='';
    for(const e of s.events.slice().reverse())el.append(h('div',{style:e.kind==='fault'?'color:var(--err)':e.kind==='warning'||e.kind==='uncertain'||e.kind==='refused'?'color:var(--warn)':''},
      new Date(e.t*1000).toLocaleTimeString()+' '+e.kind+': '+e.message));}
  if(s.settings&&iwKey('set',s.settings)&&!iwBusyIn('iw-settings')){const el=$('#iw-settings');el.innerHTML='';
    for(const f of s.settings){const inp=f.choices?h('select',{onchange:e=>iwCall('/api/iwis/settings',{key:f.key,value:e.target.value})},...f.choices.map(c=>h('option',{selected:c===f.value},c)))
        :h('input',{type:'number',step:'any',value:f.value,style:'width:80px',onchange:e=>iwCall('/api/iwis/settings',{key:f.key,value:+e.target.value})});
      el.append(h('div',{class:'irow'},h('span',{class:'lbl'},f.key,h('small',{},`default ${f.default}${f.limits?' · '+f.limits.join('..'):''}`)),inp));}}}
document.querySelectorAll('[data-iw-export]').forEach(b=>b.onclick=async()=>{try{const fmt=b.dataset.iwExport,dom=$('#iw-log-domain').value;
  const j=await api(`/api/iwis/logs?domain=${dom}&format=${fmt}&session=${$('#iw-log-session').checked?1:0}`);
  const url=URL.createObjectURL(new Blob([j.content],{type:fmt==='csv'?'text/csv':'application/json'}));const a=h('a',{href:url,download:j.filename});document.body.append(a);a.click();setTimeout(()=>{URL.revokeObjectURL(url);a.remove();},2000);}
  catch(e){toast(e.message,'err');}});

let iwBusy=false,iwTick=0;
async function iwPoll(){if(!AUTHED||iwBusy)return;iwBusy=true;try{IW=await api('/api/iwis/status');iwRenderProcess(IW);iwRenderTrays(IW);iwRenderMachine(IW);iwRenderLog(IW);
    if(iwTick++%4===0){IWSKILLS=await api('/api/iwis/skills');iwRenderSkills();}
    if(iwTick%10===1){iwLoadTeach();iwLoadCal();}}
  catch(e){}finally{iwBusy=false;}}
setInterval(iwPoll,800);
/* main-view overlay: IWIS status line and tray marker labels (only from actual detections) */
const drawOverlayIwis=drawOverlay;
drawOverlay=function(){drawOverlayIwis();try{const c=$('#ov');if(!c.classList.contains('on')||!IW)return;const x=c.getContext('2d');const r=c.getBoundingClientRect(),hh=r.height;
  const st=IW.state,txt=`IWIS ${IW.app.mode} · ${st.process}${st.active_skill?' · '+st.active_skill.replace('iwis_',''):''}${st.input_slot?' · in '+st.input_slot:''}${st.output_slot?' · out '+st.output_slot:''} · machine ${st.machine.state}${st.machine.cycle_elapsed_s!=null&&st.machine.state==='RUNNING'?' '+iwf(st.machine.cycle_elapsed_s)+' s':''}`;
  chip(x,8,hh-28,txt,st.process==='FAULT'?'#f87171':IW.app.mode==='SIMULATION'?'#a5b4fc':'#fbbf24');
  const P=HUD.perception||{},mk=(IWCAL&&IWCAL.markers)||{},img=VIEW==='recognition'?$('#cam-raw'):rgbImg,R=imageRect(img,r.width,hh);
  for(const m of P.markers||[]){const role=Object.entries(mk).find(([k,v])=>v&&v.pattern===m.name);if(!role)continue;let ax=0,ay=0,n=0;for(const q of m.quads)for(const p of q){ax+=R.x+p[0]*R.w;ay+=R.y+p[1]*R.h;n++;}
    if(n)chip(x,ax/n,ay/n+20,role[0].replace('_',' ')+' reference','#fbbf24');}}catch(e){}};
setInterval(()=>{if(VIEW==='main'||VIEW==='recognition')drawOverlay();},1000);
"""


def build_page(page: str, patch) -> str:
    """The V4 page with the IWIS sections, styles and script (exact-text patches, fail loudly)."""
    page = patch(page, '<div class="insp-body" id="insp-body">', '<div class="insp-body" id="insp-body">' + SECTIONS)
    page = patch(page, "</style>", CSS + "</style>")
    if "<title>G1 Dashboard V4</title>" in page:
        page = patch(page, "<title>G1 Dashboard V4</title>", f"<title>{TITLE}</title>")
    head, sep, tail = page.rpartition("bootAuth();\n</script>")
    if not sep:
        raise RuntimeError("V4 page changed; IWIS cannot find the main script's bootAuth() call")
    return head + JS + sep + tail
