import {createKinematicsDashboard} from './kinematics-dashboard.js?v=0.4.0';
import { importDesign, readLibrary, STORAGE } from './migration.js?v=0.4.0';
import {newDesign,preset,clone,TOPOLOGIES,title,normalizeAxle,generatePoints,changeDimensions,validateDesign,isMoving,hardpointLabel,TIRE_TREAD_WIDTH_MAX,ACTUATION_ATTACHMENTS,getActuationAttachment} from './model.js?v=0.4.0';
import {solveAxle} from './solver.js?v=0.2.12';
import {SuspensionViewer} from './viewer.js?v=0.4.0';
import {steeringAxisGeometry} from './steering-axis.js?v=0.4.0';
import {evaluateHardpointEdits} from './hardpoint-edits.js?v=0.2.12';
import {attachHardpointImport} from './hardpoint-import-dialog.js?v=0.4.2';
import {axlePointToFront,frontPointToAxle} from './coordinate-frames.js?v=0.2.11';
import {ARB_POINTS,newAntiRollBar,arbComplete,arbPreviewGeometry} from './arb.js?v=0.2.7';
import {OBSTACLE_TYPES,newObstacles,obstacleComplete} from './obstacles.js?v=0.2.5';
import {evaluateHeavePosition,scanHeaveTravel} from './interference.js?v=0.2.12';
const $=id=>document.getElementById(id);
let design=newDesign(),active='front',saved=[],rejected=[],libraryNotice='',storageReadable=true,bump=0,rack=0,heavePosition=0,heavePreviewActive=false,lastHeaveScan=null,toastTimer,dirty=false;
let hardpointDrafts={},hardpointMessages={};
let importPendingIssue='';
try {
  const library=readLibrary(localStorage);saved=library.saved;rejected=library.rejected;
  if(library.migrated)libraryNotice=`Converted ${library.migrated} saved design(s) to SAE J670 Z-down. Original v1 storage is retained.`;
  if(rejected.length)libraryNotice+=` ${rejected.length} unreadable design(s) retained in storage but cannot be opened.`;
} catch { storageReadable=false;libraryNotice='Saved library could not be read. Export JSON to keep new work; the stored library will not be overwritten.'; }
const viewer=new SuspensionViewer($('scene'));
const viewerPanel=document.querySelector('.viewer-panel'), previewColumn=document.querySelector('.preview-column');
let exploring=false;
const dashboard=createKinematicsDashboard($('kinematics-dashboard'),{
  getDesign:()=>design,
  onSettingsChange:settings=>{design.kinematics=settings;markDirty();update();},
  onInputsEdited:()=>markDirty(),
  onPoseChange:poses=>{
    if(poses) $('legacy-motion').open=false;
    update();
  },
  onAxleChange:axle=>{active=axle;fields();update();},
});
attachHardpointImport({
  getDesign:()=>design,
  getAxle:()=>active,
  pendingIssue:()=>importPendingIssue,
  apply:preview=>{
    design=preview.design;
    const axles=[...new Set(preview.points.map(point=>point.axle))];
    if(axles.length===1) active=axles[0];
    for(const axle of axles){
      const count=preview.points.filter(point=>point.axle===axle).length;
      hardpointMessages[axle]=`Applied ${count} spreadsheet hardpoint${count===1?'':'s'} to the ${axle} axle. Live preview updated.`;
    }
    resetMotion();markDirty();fields();update();
    toast('Spreadsheet applied. Save the design to keep these coordinates.');
  },
});
function leaveDashboard() {
  exploring=false;document.querySelector('main').classList.remove('exploring-kinematics');
  previewColumn.prepend(viewerPanel);$('kinematics-panel').hidden=true;$('kinematics-step').classList.remove('current');
}
$('legacy-motion').addEventListener('toggle',()=>{if(exploring)update();});
document.addEventListener('studio-theme-change',()=>viewer.draw());
const escape=value=>String(value).replace(/[&<>"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
const inputFrame={frame:'FRONT_AXLE'};
const coordinateOffset=(axle,axis)=>axle==='rear'&&Number(axis)===0?design.wheelbase:0;
const frontCoordinate=(value,axle,axis)=>value===null?null:value-coordinateOffset(axle,axis);
const localCoordinate=(value,axle,axis)=>value===null?null:value+coordinateOffset(axle,axis);
function toast(message) { $('toast').textContent=message;$('toast').classList.add('visible');clearTimeout(toastTimer);toastTimer=setTimeout(()=>$('toast').classList.remove('visible'),4200); }
function markDirty() {dirty=true;lastHeaveScan=null;$('save-state').textContent='Unsaved changes';}
function resetMotion() {bump=0;rack=0;heavePosition=0;heavePreviewActive=false;$('bump').value=0;$('steer').value=0;$('heave-position').value=0;}
function fields() {
  const a=design.axles[active];
  $('design-name').value=design.name;$('wheelbase').value=design.wheelbase;$('wheel-diameter').value=design.wheelDiameter;
  $('tire-width').value=a.tireTreadWidth??'';$('tire-width').max=TIRE_TREAD_WIDTH_MAX;$('tire-width').setCustomValidity('');
  $('heave-compression').value=design.heaveTravel.compression;$('heave-rebound').value=design.heaveTravel.rebound;
  heavePosition=Math.max(-design.heaveTravel.rebound,Math.min(design.heaveTravel.compression,heavePosition));
  $('link-od-fields').innerHTML=`<label class="field">Shared suspension link OD <div class="number-wrap"><input id="link-od" data-link-od="true" type="number" min="0.001" step="any" value="${design.interference.linkOD??''}" placeholder="mm" aria-label="Shared suspension link outer diameter"></div></label><p class="hint">Use the largest link OD in the real design. The same conservative OD is applied to suspension links, pushrods/pullrods, and bell-crank arms. Leave blank until known.</p>`;
  $('heave-position').min=-design.heaveTravel.rebound;$('heave-position').max=design.heaveTravel.compression;$('heave-position').step=.1;$('heave-position').value=heavePosition;
  $('heave-position-value').textContent=`${heavePosition.toFixed(1)} mm`;
  for(const [id,key] of Object.entries({'track':'track','rack-length':'rackLength','rack-travel':'rackTravel','spring-od':'springOD','damper-od':'damperOD','actuation':'actuation','mounting':'mounting'})) $(id).value=typeof a[key]==='number'?Number(a[key].toFixed(3)):a[key];
  $('steered').checked=a.steered;$('rack-length').disabled=!a.steered;$('rack-travel').disabled=!a.steered;
  $('actuation').disabled=a.topology==='macpherson';$('mounting').disabled=a.topology==='macpherson';
  const attachment=getActuationAttachment(a),attachmentChoices=a.topology==='double-wishbone'?Object.entries(ACTUATION_ATTACHMENTS):[['upright','Upright']];
  $('actuation-attachment').innerHTML=attachmentChoices.map(([value,label])=>`<option value="${value}">${label}</option>`).join('');
  $('actuation-attachment').value=attachment;$('actuation-attachment').disabled=a.topology!=='double-wishbone';
  $('attachment-note').textContent=a.topology==='macpherson'?'MacPherson uses its strut endpoints; there is no separate outer actuation pickup.':a.topology==='multi-link'?'Upright attachment is supported for multi-link. A link-mounted offset pickup needs additional joint and orientation data.':`Applies to the ${active} axle. Choose the member that physically carries the pickup; its entered XYZ coordinates are preserved. Older designs retain Upright until changed.`;
  $('compatibility-note').textContent=a.topology==='macpherson'?'MacPherson uses a direct-acting, telescopic strut.':a.actuation==='direct'?'Direct actuation connects the coilover to the selected pickup attachment.':'Pushrod and pullrod actuation use a bell crank to drive the coilover.';
  document.querySelectorAll('[data-axle]').forEach(b=>b.setAttribute('aria-selected',b.dataset.axle===active));
  document.querySelectorAll('[data-topology]').forEach(b=>b.setAttribute('aria-pressed',b.dataset.topology===a.topology));
  bump=Math.max(-design.heaveTravel.rebound,Math.min(design.heaveTravel.compression,bump));
  $('bump').min=-design.heaveTravel.rebound;$('bump').max=design.heaveTravel.compression;$('bump').step=.1;$('bump').value=bump;
  $('steer').min=-a.rackTravel/2;$('steer').max=a.rackTravel/2;$('steer').step=.5;$('steer').disabled=!a.steered;
  renderARB();renderObstacles();
  if(!$('hardpoints-panel').hidden)renderHardpoints();else $('hardpoint-rows').replaceChildren();
}
function renderARB() {
  const arb=design.axles[active].antiRollBar,enabled=arb?.enabled===true;
  $('arb-enabled').checked=enabled;$('arb-enabled').setAttribute('aria-expanded',String(enabled));
  $('arb-inputs').hidden=!enabled;
  $('arb-point-fields').innerHTML=enabled?ARB_POINTS.map(({key,label,description})=>`<fieldset class="arb-point"><legend>${label}</legend><p class="hint">${description}</p><div class="arb-coordinates">${'XYZ'.split('').map((axis,i)=>`<label class="field">${axis}<input type="number" step="any" min="${-10000-coordinateOffset(active,i)}" max="${i===1?0:10000-coordinateOffset(active,i)}" value="${frontCoordinate(arb.points[key][i],active,i)??''}" placeholder="mm" data-arb-point="${key}" data-axis="${i}" aria-label="ARB ${label} ${axis}"></label>`).join('')}</div></fieldset>`).join(''):'';
}
function renderObstacles() {
  const values=design.obstacles||newObstacles();
  $('obstacle-fields').innerHTML=OBSTACLE_TYPES.map(({key,label,dimensions})=>{
    const obstacle=values[key],centerFields='XYZ'.split('').map((axis,index)=>`<label class="field">${axis}<input type="number" step="any" min="${-10000-coordinateOffset(obstacle.referenceAxle,index)}" max="${10000-coordinateOffset(obstacle.referenceAxle,index)}" value="${frontCoordinate(obstacle.center[index],obstacle.referenceAxle,index)??''}" placeholder="mm" data-obstacle-kind="${key}" data-obstacle-field="center" data-axis="${index}" aria-label="${label} center ${axis} in mm"></label>`).join('');
    const dimensionFields=dimensions.map(({key:dimension,label:dimensionLabel,axis})=>`<label class="field">${dimensionLabel} (${axis})<input type="number" step="any" min="0.001" max="10000" value="${obstacle.dimensions[dimension]??''}" placeholder="mm" data-obstacle-kind="${key}" data-obstacle-field="${dimension}" aria-label="${label} ${dimensionLabel} in mm"></label>`).join('');
    return `<fieldset class="obstacle-card"><legend>${label}</legend><div class="obstacle-card-heading"><label class="switch-label"><input type="checkbox" data-obstacle-visible="${key}" ${obstacle.visible?'checked':''} aria-label="Show ${label.toLowerCase()} in preview"> Show in preview</label></div><label class="field obstacle-reference">Moves with wheelbase changes<select data-obstacle-reference="${key}" aria-label="${label} wheelbase-change anchor"><option value="front" ${obstacle.referenceAxle==='front'?'selected':''}>Front axle datum</option><option value="rear" ${obstacle.referenceAxle==='rear'?'selected':''}>Rear axle datum</option></select></label><div class="obstacle-subheading">CENTER · FRONT ORIGIN · SAE J670</div><div class="obstacle-coordinates">${centerFields}</div><div class="obstacle-subheading">DIMENSIONS</div><div class="obstacle-dimensions">${dimensionFields}</div><p class="hint obstacle-status" id="obstacle-${key}-status" role="status"></p></fieldset>`;
  }).join('');
}
function renderHeaveStatus(errors, current, inputIssue='') {
  const target=$('heave-check-results'),linkOD=design.interference?.linkOD;
  if(inputIssue) {target.innerHTML=`<p class="solver-status error">${escape(inputIssue)} Previous travel-scan results have been cleared.</p>`;return;}
  if(errors.length) {target.innerHTML='<p class="hint">Correct the design validation errors before running the interference check.</p>';return;}
  if(!Number.isFinite(linkOD)||linkOD<=0) {target.innerHTML='<p class="hint">Enter the shared suspension-link OD to check links and dampers.</p>';return;}
  let html=`<p class="hint heave-current" role="status">`;
  if(!current?.ok) html+=`Heave position ${heavePosition.toFixed(1)} mm could not be checked: ${escape(current?.reason||'No solved position.')}`;
  else if(current.contacts.length) html+=`<strong class="interference-warning">${current.contacts.length} modeled interference${current.contacts.length===1?'':'s'} at ${heavePosition.toFixed(1)} mm.</strong> ${current.contacts.map(item=>escape(item.target)).join('; ')}`;
  else html+=`No modeled interference at the selected ${heavePosition.toFixed(1)} mm heave position.`;
  html+='</p>';
  if(!lastHeaveScan) html+='<p class="hint">Run the full travel scan to find contact ranges. The slider checks its selected position directly.</p>';
  else if(!lastHeaveScan.ok) html+=`<p class="solver-status error">Full sweep incomplete: ${escape(lastHeaveScan.reason)}</p>`;
  else {
    html+=`<p class="hint">Full sweep completed: ${lastHeaveScan.sampleCount} solved positions, wheel-center spacing no greater than ${lastHeaveScan.sampleStepMm} mm, contact boundaries refined to ${lastHeaveScan.boundaryToleranceMm} mm. Checked ${lastHeaveScan.obstacleCount} complete visible packaging envelope${lastHeaveScan.obstacleCount===1?'':'s'}; link-to-link and link-to-damper pairs are included. Members sharing a pivot are skipped because joint and bracket solids are not defined.</p>`;
    if(lastHeaveScan.events.length) {
      html+='<div class="heave-events" role="list">'+lastHeaveScan.events.map(event=>`<button type="button" class="heave-event" data-heave-seek="${event.firstContactTravel}" role="listitem"><strong>${escape(event.target)}</strong><small>${event.startTravel.toFixed(2)} to ${event.endTravel.toFixed(2)} mm · minimum ${event.minimumClearanceMm.toFixed(2)} mm at ${event.minimumTravel.toFixed(2)} mm</small></button>`).join('')+'</div>';
    } else if(lastHeaveScan.minima.length) {
      const closest=lastHeaveScan.minima[0];
      html+=`<p class="solver-status">No interference found at sampled positions. Closest modeled pair: ${escape(closest.target)}, ${closest.clearanceMm.toFixed(2)} mm clearance at ${closest.travel.toFixed(2)} mm.</p>`;
    } else html+='<p class="solver-status">No complete link or obstacle geometry was available for a distance result.</p>';
    html+='<p class="hint">Capsule model: straight centerlines with round diameter and rounded ends. Contact is clearance ≤ 0 mm. A feature narrower than the 0.25 mm scan spacing may fall between samples; the slider evaluates each selected travel position and contacting boundaries are bracket-refined.</p>';
  }
  html+='<p class="hint">Springs, tires, uprights, anti-roll-bar geometry, and joint/bracket solids are not included.</p>';
  target.innerHTML=html;
}
function update() {
  const a=design.axles[active],errors=validateDesign(design);
  const pendingAxles=Object.keys(hardpointDrafts);
  const pendingIssues=pendingAxles.map(axle=>{
    const evaluation=evaluateHardpointEdits(design,axle,hardpointDrafts[axle],inputFrame);
    return `${title(axle)} hardpoint edits not applied: ${evaluation.errors.join(' ')||'Finish the entry in the hardpoint editor or discard the unaccepted edits.'}`;
  });
  const invalidInput=[...document.querySelectorAll('input[type=number]')].find(input=>!input.disabled&&(input.dataset.kinematicsInput?(input.dataset.kinSetting&&!input.checkValidity()):(!(input.dataset.arbPoint||input.dataset.obstacleField||input.dataset.linkOd||input.dataset.tireWidth)&&input.value===''||!input.checkValidity())));
  const invalidField=!!invalidInput||pendingAxles.length>0||dashboard.hasPendingInputs(),invalidInputLabel=invalidInput?(invalidInput.getAttribute('aria-label')||title(invalidInput.id||'numeric input')):'';
  const inputIssue=pendingIssues.length?pendingIssues.join(' '):invalidInput?`Enter a valid number for ${invalidInputLabel} before solving motion.`:dashboard.hasPendingInputs()?'Correct or discard unaccepted kinematics model inputs before saving or solving.':'';
  importPendingIssue = invalidField ? `Finish or discard the pending editor input before applying a spreadsheet. ${inputIssue}` : '';
  if(invalidField)lastHeaveScan=null;
  dashboard.sync({valid:!errors.length&&!invalidField,activeAxle:active});
  const dashboardPose=exploring&&!$('legacy-motion').open?dashboard.getPose(active):null;
  const pythonPreview=exploring&&!$('legacy-motion').open;
  const kinematicResult=errors.length||invalidField||pythonPreview?null:solveAxle(a,bump,rack);
  const linkOD=design.interference?.linkOD;
  const heaveCurrent=!errors.length&&!invalidField&&Number.isFinite(linkOD)&&linkOD>0?evaluateHeavePosition({axle:a,design,activeAxle:active,travel:heavePosition}):null;
  const result=pythonPreview?dashboardPose:(heavePreviewActive&&heaveCurrent?.ok?heaveCurrent.solved:kinematicResult);
  const highlightSegments=!dashboardPose&&heavePreviewActive&&heaveCurrent?.ok?new Set(heaveCurrent.contacts.flatMap(item=>item.memberIds)):new Set();
  const visibleCorner = result?.left?.ok ? result.left : result?.right?.ok ? result.right : null;
  const axis = pythonPreview && result && !visibleCorner
    ? {available:false,reason:'Steering axis unavailable at this sample. Both corner poses failed.'}
    : steeringAxisGeometry(a.topology, (pythonPreview || result?.ok) && visibleCorner ? visibleCorner.points : a.hardpoints);
  const axisShown=$('show-steering-axis').checked;
  viewer.showSteeringAxis=axisShown;
  viewer.update(a,design.wheelDiameter,result,{pythonPose:pythonPreview,obstacles:design.obstacles||{},activeAxle:active,wheelbase:design.wheelbase,linkOD,highlightSegments});
  $('show-steering-axis').disabled=!axis.available;
  $('steering-axis-legend').hidden=!axis.available||!axisShown;
  $('steering-axis-note').textContent=!axis.available?axis.reason:`${axisShown?'Dashed steering axis':'Steering axis hidden'}: ${axis.definition}.${a.topology==='macpherson'?' The strut shaft is shown separately and can have a different direction.':''} The axis follows the current joints; wheels use the full 3D upright rotation.${result&&!result.ok?(pythonPreview?' Unsolved corners are hidden.':' Motion unavailable; showing the static reference.'):''}`;
  $('interference-legend').hidden=!highlightSegments.size;
  $('run-heave-check').disabled=errors.length>0||invalidField||!Number.isFinite(linkOD)||linkOD<=0;
  $('fit-all').setAttribute('aria-pressed',String(viewer.fitMode));if(viewer.fitMode)document.querySelectorAll('[data-view]').forEach(button=>button.setAttribute('aria-pressed','false'));
  $('viewer-axle').textContent=`${active.toUpperCase()} AXLE`;$('viewer-topology').textContent=TOPOLOGIES[a.topology].name;$('viewer-detail').textContent=invalidField?'Invalid input · Last accepted static geometry':`${title(a.actuation)} · ${title(a.mounting)}${a.topology==='macpherson'?'':` · Pickup: ${ACTUATION_ATTACHMENTS[getActuationAttachment(a)]}`}`;
  $('preview-input-status').hidden=!invalidField;
  $('preview-input-status').textContent=inputIssue?`${inputIssue} The preview retains the last accepted coordinates.`:'';
  $('hardpoint-status').classList.toggle('error',invalidField);
  $('hardpoint-status').textContent=inputIssue||hardpointMessages[active]||'Enter coordinates to update the live preview. Incomplete or invalid entries stay editable until corrected.';
  $('hardpoint-frame-note').textContent=`All XYZ inputs use the front-axle ground origin. Front datum X = 0 mm; rear datum X = ${-design.wheelbase} mm. +X forward · +Y right · +Z down. Left-side Y and height above ground Z are negative.`;
  $('preview-frame-note').textContent=`Front-origin coordinates · Front datum [0, 0, 0] mm · Rear datum [${-design.wheelbase}, 0, 0] mm · Wheelbase ${design.wheelbase} mm. Only the selected axle suspension is shown.`;
  if(pythonPreview&&!invalidField) {
    const notes=[];
    if(!dashboardPose)notes.push('Static reference. Run the Python sweep to calculate and inspect motion.');
    else if(!dashboardPose.ok)notes.push('Only solved corners are drawn at this sample. See the joint and travel diagnostics below.');
    else {
      if(dashboardPose.left.alignmentReference==='nominal-zero-static-alignment')notes.push('Static alignment is unknown: wheel circles use a nominal zero-alignment spindle for illustration. Alignment and contact-dependent graphs are unavailable.');
      if(!dashboardPose.left.actuator.ok||!dashboardPose.right.actuator.ok)notes.push('Unresolved actuator geometry is hidden. Enter the rocker axis or review the reported closure failure.');
    }
    $('preview-input-status').hidden=!notes.length;$('preview-input-status').textContent=notes.join(' ');
  }
  $('discard-hardpoint-edits').hidden=!hardpointDrafts[active];
  $('stat-track').innerHTML=`${a.track.toLocaleString(undefined,{maximumFractionDigits:1})} <span>mm</span>`;
  $('stat-points').textContent=Object.keys(a.hardpoints).length;$('stat-solver').textContent=TOPOLOGIES[a.topology].solver;
  $('tire-viewer-note').textContent=a.tireTreadWidth>0?`${a.tireTreadWidth} mm tread width · Ideal circular tread band. Tire section width and sidewall profile are not defined.`:'Tread width unentered · Showing the outer-diameter circle only; no tread width is assumed.';
  const arbEnabled=a.antiRollBar?.enabled===true,arbReady=arbComplete(a.antiRollBar),arbPreview=arbPreviewGeometry(a.antiRollBar);
  const invalidArb=[...$('arb-point-fields').querySelectorAll('input')].find(input=>!input.validity.valid);
  $('arb-status').classList.toggle('error',!!invalidArb);
  $('arb-status').textContent=invalidArb?'Use the coordinate range shown by each input; X is measured from the front origin. Left-side Y must be zero or negative. Only complete valid XYZ points are previewed.':arbReady?'All ARB points entered and shown.':arbPreview.layoutComplete?'U-bar and both drop links shown. Chassis bearing location is unentered; its marker is optional for this preview and is not inferred.':arbPreview.enteredPointCount?`${arbPreview.enteredPointCount} of 4 left-side points shown, with their mirrored right-side points. Unentered: ${arbPreview.missingLabels.join(', ')}. Segments appear when both endpoints are entered; unknown coordinates stay blank.`:'Enter XYZ for any ARB point to preview it. The bar bend, lever-arm tip, and suspension pickup define the displayed bar and links; the bearing marker is optional. A checkbox alone does not define a location.';
  $('arb-legend').hidden=!arbPreview.points.length;
  $('arb-viewer-note').hidden=!arbEnabled;
  $('arb-viewer-note').textContent=arbReady?'U-bar ARB · static reference, including during bump and steering.':arbPreview.layoutComplete?'U-bar ARB · static bar and drop links. Bearing location unentered; no bearing marker inferred.':arbPreview.points.length?`U-bar ARB · partial static layout (${arbPreview.enteredPointCount}/4 left-side points). Unentered: ${arbPreview.missingLabels.join(', ')}. No missing geometry is inferred.`:'U-bar ARB · no complete XYZ points entered yet.';
  const arbSolved=pythonPreview&&dashboardPose?.ok&&dashboardPose.left.arb?.available&&dashboardPose.right.arb?.available;
  if(arbSolved) {
    $('arb-viewer-note').textContent='U-bar ARB · solved rigid arms and drop links at the selected Python sweep position. Shaft twist is geometric; no stiffness or forces are inferred.';
    $('arb-legend').innerHTML='<i class="arb"></i> U-bar ARB (solved)';
  } else if(pythonPreview && dashboardPose && (!dashboardPose.ok || dashboardPose.left.arb?.setupGeometryUnavailable || dashboardPose.right.arb?.setupGeometryUnavailable)) {
    $('arb-legend').hidden=true;
    $('arb-viewer-note').textContent='The U-bar geometry is unresolved at this setup or travel position.';
  } else $('arb-legend').innerHTML='<i class="arb"></i> U-bar ARB (static)';
  let hasVisibleObstacle=false;
  for(const {key,label} of OBSTACLE_TYPES) {
    const obstacle=design.obstacles?.[key],visible=obstacle?.visible===true,ready=obstacleComplete(obstacle,key);
    const invalid=[...$('obstacle-fields').querySelectorAll(`[data-obstacle-kind="${key}"]`)].some(input=>input.type==='number'&&!input.checkValidity());
    $(`${key}-legend`).hidden=!visible||!ready;
    const status=$(`obstacle-${key}-status`);status.classList.toggle('error',invalid);
    status.textContent=invalid?'Use the center-coordinate range shown by each input and dimensions greater than 0 up to 10000 mm. All centers use the front origin.':!visible?'Hidden from the preview and heave check; entered values are retained.':ready?'Shown in both axle views and included in heave clearance checks.':'Enter all center coordinates and dimensions to show and check this envelope; incomplete geometry can be saved.';
    hasVisibleObstacle||=visible;
  }
  $('obstacle-viewer-note').hidden=!hasVisibleObstacle;
  $('obstacle-viewer-note').textContent='Packaging envelopes use SAE J670 Z-down millimeters and remain static during suspension motion. Complete envelopes with “Show in preview” enabled are included in the heave interference check.';
  $('axle-summary').innerHTML=Object.entries(design.axles).map(([name,axle])=>`<div class="summary-row"><span class="axle-icon">${name==='front'?'F':'R'}</span><div><strong>${title(name)} axle · ${TOPOLOGIES[axle.topology].name}</strong><small>${title(axle.actuation)} / ${title(axle.mounting)} · ${axle.steered?'Steered':'Fixed toe links'}</small></div><span>${Number(axle.track.toFixed(1))} mm</span></div>`).join('');
  $('bump-value').textContent=`${bump} mm`;$('steer-value').textContent=`${rack} mm`;$('heave-position-value').textContent=`${heavePosition.toFixed(1)} mm`;
  if(invalidField) $('solver-results').innerHTML=`<p class="solver-status error">${escape(inputIssue)} The preview shows static geometry from the last accepted values.</p>`;
  else if(errors.length) $('solver-results').innerHTML=`<p class="solver-status error">${errors.map(escape).join('<br>')}</p>`;
  else if(!result?.ok) $('solver-results').innerHTML=`<p class="solver-status error">${escape(result?.left?.reason||result?.right?.reason||(pythonPreview?'Run the Python sweep to inspect a calculated position.':'No nearby assembly solution.'))} ${pythonPreview&&dashboardPose?'Only solved corners are shown.':'Showing static geometry.'}</p>`;
  else $('solver-results').innerHTML=`<div class="solver-metrics"><span>Left Δ camber <strong>${result.left.camber.toFixed(2)}°</strong></span><span>Left Δ toe-in <strong>${result.left.toe.toFixed(2)}°</strong></span><span>Right Δ toe-in <strong>${result.right.toe.toFixed(2)}°</strong></span><span>Left / right steer <strong>${result.left.steer.toFixed(2)}° / ${result.right.steer.toFixed(2)}°</strong></span><span>Left damper compression <strong>${(result.left.compression===null?'Unavailable':result.left.compression.toFixed(2))} mm</strong></span></div><p class="solver-status">● Position solved · maximum constraint residual ${Math.max(result.left.error,result.right.error).toFixed(5)} mm</p>`;
  renderHeaveStatus(errors,heaveCurrent,inputIssue);
  $('save').disabled=!storageReadable||errors.length>0||invalidField;$('export').disabled=errors.length>0||invalidField;
  if(!$('hardpoints-panel').hidden && !document.activeElement?.dataset.point) renderHardpoints();
}
function renderHardpoints() {
  $('hardpoint-axle').textContent=`/ ${title(active)} axle`;
  const a=design.axles[active];
  $('hardpoint-rows').innerHTML=Object.entries(a.hardpoints).map(([key,xyz])=>`<tr><td>${hardpointLabel(key)}</td>${axlePointToFront(xyz,active,design.wheelbase).map((n,i)=>`<td><input type="number" step="any" min="${-10000-coordinateOffset(active,i)}" max="${10000-coordinateOffset(active,i)}" value="${escape(hardpointDrafts[active]?.[key]?.[i]??String(n))}" data-point="${key}" data-axis="${i}" aria-label="${hardpointLabel(key)} ${'XYZ'[i]}"></td>`).join('')}<td>${key==='actuation_outer'?ACTUATION_ATTACHMENTS[getActuationAttachment(a)]:isMoving(key)?'Upright':key.startsWith('rocker_')&&key!=='rocker_pivot'?'Rocker':'Chassis'}</td></tr>`).join('');
}
function reveal(panel) {
  if(panel==='kinematics-panel') {
    exploring=true;document.querySelector('main').classList.add('exploring-kinematics');
    $('kinematics-panel').hidden=false;$('legacy-motion').open=false;
    $('kinematics-preview-host').append(viewerPanel);
    for(const id of ['configure-step','hardpoints-step'])$(id).classList.remove('current');
    $('kinematics-step').classList.add('current');dashboard.open();update();
    document.querySelector('.workflow').scrollIntoView({behavior:'smooth',block:'start'});return;
  }
  leaveDashboard();$(panel).hidden=false;
  if(panel==='hardpoints-panel') {
    document.querySelector('.workspace-grid').classList.add('editing-hardpoints');
    $('configure-step').classList.remove('current');$('hardpoints-step').classList.add('current');
    renderHardpoints();viewer.fitAll();update();
    document.querySelector('.workspace-grid').scrollIntoView({behavior:'smooth',block:'start'});
  } else $(panel).scrollIntoView({behavior:'smooth',block:'start'});
}
function geometryChange(change,attachmentReset=false) {
  const a=design.axles[active], customized=JSON.stringify(a.hardpoints)!==JSON.stringify(generatePoints(a,design.wheelDiameter));
  if((customized||hardpointDrafts[active]||attachmentReset)&&!confirm(`Changing topology or actuation replaces this axle’s current hardpoints and unaccepted edits with generated geometry.${attachmentReset?' This topology does not support wishbone pickup attachment; the attachment will reset to Upright.':''} Continue?`)) {fields();return;}
  change(a);normalizeAxle(a);a.hardpoints=generatePoints(a,design.wheelDiameter);delete hardpointDrafts[active];delete hardpointMessages[active];resetMotion();markDirty();fields();update();
}
for(const button of document.querySelectorAll('[data-axle]'))button.addEventListener('click',()=>{active=button.dataset.axle;lastHeaveScan=null;resetMotion();fields();update();});
for(const button of document.querySelectorAll('[data-topology]'))button.addEventListener('click',()=>{if(button.dataset.topology!==design.axles[active].topology)geometryChange(a=>a.topology=button.dataset.topology,button.dataset.topology!=='double-wishbone'&&getActuationAttachment(design.axles[active])!=='upright');});
$('actuation-attachment').addEventListener('change',()=>{
  const a=design.axles[active];a.actuationAttachment=$('actuation-attachment').value;
  resetMotion();markDirty();update();
});
$('actuation').addEventListener('change',()=>geometryChange(a=>a.actuation=$('actuation').value));
$('mounting').addEventListener('change',()=>geometryChange(a=>{a.mounting=$('mounting').value;a.actuation=a.mounting==='direct'?'direct':a.actuation==='direct'?'pushrod':a.actuation;}));
function validInput(input) {if(input.value.trim()===''||!input.checkValidity()){update();return false;}return true;}
for(const [id,key] of Object.entries({'track':'track','rack-length':'rackLength','rack-travel':'rackTravel','spring-od':'springOD','damper-od':'damperOD'})) $(id).addEventListener('input',()=>{
  const input=$(id);if(!validInput(input))return;
  const a=design.axles[active],backup=clone(a);changeDimensions(a,key,Number(input.value));
  const errors=validateDesign(design);if(errors.length){design.axles[active]=backup;fields();update();toast(errors[0]);return;}
  delete hardpointMessages[active];resetMotion();markDirty();update();
  if(key==='track')$('rack-length').value=Number(a.rackLength.toFixed(3));
});
$('steered').addEventListener('change',()=>{design.axles[active].steered=$('steered').checked;resetMotion();markDirty();fields();update();});
$('tire-width').addEventListener('input',()=>{
  const input=$('tire-width');input.setCustomValidity(input.value!==''&&Number(input.value)<=0?'Tire tread width must be greater than 0 mm.':'');
  markDirty();if(!input.checkValidity()){update();return;}
  design.axles[active].tireTreadWidth=input.value===''?null:Number(input.value);update();
});
$('arb-enabled').addEventListener('change',()=>{
  const a=design.axles[active];a.antiRollBar??=newAntiRollBar();a.antiRollBar.enabled=$('arb-enabled').checked;
  markDirty();renderARB();update();
});
$('arb-point-fields').addEventListener('input',e=>{
  const input=e.target;if(!input.dataset.arbPoint)return;
  if(!input.checkValidity()){update();return;}
  const arb=design.axles[active].antiRollBar;
  const axis=Number(input.dataset.axis);
  arb.points[input.dataset.arbPoint][axis]=localCoordinate(input.value===''?null:Number(input.value),active,axis);
  markDirty();update();
});
$('obstacle-fields').addEventListener('change',e=>{
  const input=e.target;
  if(input.dataset.obstacleVisible){
    const collection=design.obstacles??=newObstacles();collection[input.dataset.obstacleVisible].visible=input.checked;markDirty();update();return;
  }
  if(input.dataset.obstacleReference){
    const collection=design.obstacles??=newObstacles(),obstacle=collection[input.dataset.obstacleReference];
    const center=frontPointToAxle(axlePointToFront(obstacle.center,obstacle.referenceAxle,design.wheelbase),input.value,design.wheelbase);
    if(center.some(value=>value!==null&&Math.abs(value)>10000)){input.value=obstacle.referenceAxle;toast('This anchor would exceed the stored coordinate range. The envelope has not moved.');return;}
    obstacle.center=center;obstacle.referenceAxle=input.value;markDirty();renderObstacles();update();
  }
});
$('obstacle-fields').addEventListener('input',e=>{
  const input=e.target;if(!input.dataset.obstacleField)return;
  markDirty();if(!input.checkValidity()){update();return;}
  const collection=design.obstacles??=newObstacles(),obstacle=collection[input.dataset.obstacleKind],field=input.dataset.obstacleField,value=input.value===''?null:Number(input.value);
  if(field==='center')obstacle.center[Number(input.dataset.axis)]=localCoordinate(value,obstacle.referenceAxle,input.dataset.axis);else obstacle.dimensions[field]=value;
  update();
});
$('link-od-fields').addEventListener('input',e=>{
  const input=e.target;if(input.id!=='link-od')return;
  markDirty();if(input.value!==''&&!input.checkValidity()){update();return;}
  design.interference.linkOD=input.value===''?null:Number(input.value);update();
});
$('design-name').addEventListener('input',()=>{design.name=$('design-name').value;markDirty();update();});
$('wheelbase').addEventListener('input',()=>{
  const unfinished=[...document.querySelectorAll('[data-arb-point],[data-obstacle-field]')].find(input=>!input.checkValidity());
  if(unfinished){$('wheelbase').value=design.wheelbase;toast('Correct the invalid ARB or obstacle entry before changing wheelbase. Your entry has been retained.');update();return;}
  if(!validInput($('wheelbase')))return;
  design.wheelbase=Number($('wheelbase').value);hardpointMessages={};markDirty();renderARB();renderObstacles();update();
});
$('wheel-diameter').addEventListener('input',()=>{
  if(!validInput($('wheel-diameter')))return;const diameter=Number($('wheel-diameter').value),dz=(diameter-design.wheelDiameter)/2;
  for(const a of Object.values(design.axles))for(const p of Object.values(a.hardpoints))p[2]-=dz;
  for(const a of Object.values(design.axles))if(a.antiRollBar)for(const p of Object.values(a.antiRollBar.points))if(p[2]!==null)p[2]-=dz;
  if(design.obstacles)for(const obstacle of Object.values(design.obstacles))if(obstacle.center[2]!==null)obstacle.center[2]-=dz;
  design.wheelDiameter=diameter;hardpointMessages={};resetMotion();markDirty();renderARB();renderObstacles();update();
});
$('hardpoint-rows').addEventListener('input',e=>{
  const input=e.target;if(!input.dataset.point)return;
  const key=input.dataset.point,axis=Number(input.dataset.axis);
  const edits=hardpointDrafts[active]??={};(edits[key]??={})[axis]=input.value;
  markDirty();
  const evaluation=evaluateHardpointEdits(design,active,edits,inputFrame);
  if(evaluation.errors.length||!input.checkValidity()){update();return;}
  design.axles[active]=evaluation.axle;delete hardpointDrafts[active];
  hardpointMessages[active]=`${hardpointLabel(key)} ${'XYZ'[axis]} = ${frontCoordinate(evaluation.axle.hardpoints[key][axis],active,axis)} mm from the front origin applied. Live preview updated.`;
  $('track').value=evaluation.axle.track;$('rack-length').value=evaluation.axle.rackLength;
  resetMotion();update();
});
$('discard-hardpoint-edits').addEventListener('click',()=>{
  delete hardpointDrafts[active];hardpointMessages[active]='Unaccepted edits discarded. Showing the last accepted coordinates.';renderHardpoints();update();
});
$('configure-step').addEventListener('click',()=>{
  leaveDashboard();
  document.querySelector('.workspace-grid').classList.remove('editing-hardpoints');$('hardpoints-panel').hidden=true;$('hardpoint-rows').replaceChildren();
  $('configure-step').classList.add('current');$('hardpoints-step').classList.remove('current');update();
  document.querySelector('.workspace-grid').scrollIntoView({behavior:'smooth',block:'start'});
});
$('regenerate').addEventListener('click',()=>{if(!confirm(`Replace ${active} axle hardpoints and unaccepted edits with generated defaults?`))return;const a=design.axles[active];a.hardpoints=generatePoints(a,design.wheelDiameter);delete hardpointDrafts[active];delete hardpointMessages[active];resetMotion();markDirty();update();toast('Axle hardpoints regenerated.');});
for(const id of ['edit-hardpoints','hardpoints-step'])$(id).addEventListener('click',()=>reveal('hardpoints-panel'));
$('kinematics-step').addEventListener('click',()=>reveal('kinematics-panel'));
$('bump').addEventListener('input',()=>{bump=Number($('bump').value);heavePosition=Math.max(-design.heaveTravel.rebound,Math.min(design.heaveTravel.compression,bump));$('heave-position').value=heavePosition;heavePreviewActive=false;update();});
$('steer').addEventListener('input',()=>{rack=Number($('steer').value);heavePreviewActive=false;update();});
for(const [id,key] of Object.entries({'heave-compression':'compression','heave-rebound':'rebound'})) $(id).addEventListener('input',()=>{
  const input=$(id);if(!validInput(input))return;
  design.heaveTravel[key]=Number(input.value);heavePosition=Math.max(-design.heaveTravel.rebound,Math.min(design.heaveTravel.compression,heavePosition));
  bump=Math.max(-design.heaveTravel.rebound,Math.min(design.heaveTravel.compression,bump));
  $('heave-position').min=-design.heaveTravel.rebound;$('heave-position').max=design.heaveTravel.compression;$('heave-position').value=heavePosition;
  $('bump').min=-design.heaveTravel.rebound;$('bump').max=design.heaveTravel.compression;$('bump').value=bump;
  markDirty();update();
});
$('heave-position').addEventListener('input',()=>{
  heavePosition=Number($('heave-position').value);heavePreviewActive=true;bump=heavePosition;rack=0;
  $('bump').value=bump;$('steer').value=0;update();
});
$('run-heave-check').addEventListener('click',()=>{
  heavePreviewActive=true;bump=heavePosition;rack=0;$('bump').value=bump;$('steer').value=0;
  lastHeaveScan=scanHeaveTravel({axle:design.axles[active],design,activeAxle:active});update();
});
$('heave-check-results').addEventListener('click',e=>{
  const button=e.target.closest('[data-heave-seek]');if(!button)return;
  heavePosition=Number(button.dataset.heaveSeek);heavePreviewActive=true;bump=heavePosition;rack=0;
  $('heave-position').value=heavePosition;$('bump').value=bump;$('steer').value=0;update();
});
$('reset-motion').addEventListener('click',()=>{resetMotion();update();});
for(const button of document.querySelectorAll('[data-view]'))button.addEventListener('click',()=>{viewer.view(button.dataset.view);document.querySelectorAll('[data-view]').forEach(b=>b.setAttribute('aria-pressed',b===button));$('fit-all').setAttribute('aria-pressed','false');});
$('fit-all').addEventListener('click',()=>{viewer.fitAll();$('fit-all').setAttribute('aria-pressed','true');document.querySelectorAll('[data-view]').forEach(b=>b.setAttribute('aria-pressed','false'));});
$('reset-view').addEventListener('click',()=>{viewer.view('iso');document.querySelectorAll('[data-view]').forEach(b=>b.setAttribute('aria-pressed',b.dataset.view==='iso'));$('fit-all').setAttribute('aria-pressed','false');});
$('show-steering-axis').addEventListener('change',update);
$('show-labels').addEventListener('change',()=>{viewer.labels=$('show-labels').checked;viewer.draw();});
function load(d) {
  let imported;try{imported=importDesign(d);}catch(error){$('library-error').textContent=error.message;return;}
  design=imported.design;hardpointDrafts={};hardpointMessages={};active='front';dashboard.resetInputs();resetMotion();dirty=false;fields();update();$('save-state').textContent='Design loaded';$('library').close();toast(imported.migrated?`Converted ${design.name} to SAE J670 Z-down; save or export to keep v2.`:`Opened ${design.name}`);
}
function showLibrary() {
  $('library-error').textContent=libraryNotice;
  $('presets').innerHTML=[['formula','Formula / double wishbone','1200 mm front track · Pushrod · Generated starting geometry'],['road','Road car / strut + multi-link','MacPherson front · Five-link rear · Generated starting geometry'],['cr26','CR26 / original front geometry','Original FS-CR26.py front hardpoints · Rear and actuation geometry are generated; wheelbase is assumed.']].map(([id,name,description])=>`<button class="library-item" data-preset="${id}"><strong>${name} ↗</strong><small>${description}</small></button>`).join('');
  $('saved-designs').innerHTML=saved.length?saved.map((d,i)=>`<button class="library-item" data-saved="${i}"><strong>${escape(d.name)} ↗</strong><small>${TOPOLOGIES[d.axles.front.topology].name} / ${TOPOLOGIES[d.axles.rear.topology].name} · ${d.wheelbase} mm wheelbase</small></button>`).join(''):'<p class="hint">No saved designs yet. Save your first configuration to find it here.</p>';
  $('library').showModal();
}
for(const id of ['existing-design','library-nav'])$(id).addEventListener('click',showLibrary);
$('close-library').addEventListener('click',()=>$('library').close());
$('presets').addEventListener('click',e=>{const b=e.target.closest('[data-preset]');if(b)load(preset(b.dataset.preset));});
$('saved-designs').addEventListener('click',e=>{const b=e.target.closest('[data-saved]');if(b)load(saved[Number(b.dataset.saved)]);});
$('new-design').addEventListener('click',()=>{if(dirty&&!confirm('Start a new design and discard the current unsaved draft?'))return;load(newDesign());$('save-state').textContent='Unsaved design';});
$('save').addEventListener('click',()=>{
  if(!storageReadable){toast(libraryNotice);return;}
  const errors=validateDesign(design);if(errors.length){toast(errors[0]);return;}
  const next=clone(saved),index=next.findIndex(d=>d.name===design.name);
  if(index>=0)next[index]=clone(design);else next.push(clone(design));
  try{localStorage.setItem(STORAGE,JSON.stringify([...next,...rejected]));saved=next;dirty=false;$('save-state').textContent='Saved locally';toast('Design saved in this browser.');}catch{toast('Browser storage is unavailable or full. Export JSON to keep your design.');}
});
$('export').addEventListener('click',()=>{
  if(validateDesign(design).length)return;
  const blob=new Blob([JSON.stringify(design,null,2)],{type:'application/json'}),url=URL.createObjectURL(blob),a=document.createElement('a');
  a.href=url;a.download=(design.name.replace(/[^a-z0-9]+/gi,'-').toLowerCase()||'suspension')+'.json';a.click();setTimeout(()=>URL.revokeObjectURL(url),1000);toast('Design JSON exported.');
});
$('import-file').addEventListener('change',async e=>{
  const file=e.target.files[0];if(!file)return;
  try{if(file.size>1000000)throw Error('Design files must be smaller than 1 MB.');load(JSON.parse(await file.text()));}catch(error){$('library-error').textContent=error instanceof SyntaxError?'The file is not valid JSON.':error.message;}finally{e.target.value='';}
});
window.addEventListener('beforeunload',e=>{if(dirty){e.preventDefault();e.returnValue='';}});
fields();update();
if(libraryNotice)toast(libraryNotice);
