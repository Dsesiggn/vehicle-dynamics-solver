// Optional v2 extension. Unknown measurements remain null; no hardpoint changes.
export function newKinematicsSettings() {
  const axle = () => ({staticCamberDeg:null,staticToeInDeg:null,rockerAxis:[null,null,null],damperMinLengthMm:null,damperMaxLengthMm:null,brakeReaction:null,driveReaction:null,arbModel:null,arbAttachment:null,
    camberShim:{enabled:false,referenceThicknessMm:null,fittedThicknessMm:null,faceNormal:[null,null,null]}});
  return {reference:{x:null,y:null},forceReference:{cgHeightMm:null,frontBrakeFraction:null,frontDriveFraction:null},contactModel:'rigid-circle',axles:{front:axle(),rear:axle()}};
}
export function completeKinematicsSettings(value) {
  const defaults=newKinematicsSettings();if(value===undefined)return defaults;
  const copy=structuredClone(value);
  return {...defaults,...copy,forceReference:{...defaults.forceReference,...copy.forceReference},axles:Object.fromEntries(['front','rear'].map(name=>[name,{...defaults.axles[name],...copy.axles[name]}]))};
}
export function validateKinematicsSettings(value, axles) {
  if(value===undefined)return [];
  const errors=[],record=v=>v&&typeof v==='object'&&!Array.isArray(v);
  if(!record(value)||!record(value.reference)||!record(value.axles))return ['Kinematics settings must contain reference coordinates and both axle definitions.'];
  const optional=(v,limit,label)=>{if(v!==null&&(!Number.isFinite(v)||Math.abs(v)>limit))errors.push(`${label} must be blank or a finite number within ±${limit}.`);};
  for(const key of ['x','y'])optional(value.reference[key],20000,`Rig reference ${key.toUpperCase()}`);
  if(value.contactModel!=='rigid-circle')errors.push('Unsupported kinematic tire contact model.');
  if(value.forceReference!==undefined) {
    if(!record(value.forceReference))errors.push('Anti-effect force reference must be an object.');
    else for(const [key,max] of [['cgHeightMm',10000],['frontBrakeFraction',1],['frontDriveFraction',1]]) {
      const v=value.forceReference[key];
      if(v!==null&&(!Number.isFinite(v)||v<0||v>max||key==='cgHeightMm'&&v===0))errors.push(`${key} must be blank or ${key==='cgHeightMm'?'positive up to 10000 mm':'between 0 and 1'}.`);
    }
  }
  for(const name of ['front','rear']) {
    const a=value.axles[name];
    if(!record(a)){errors.push(`${name}: missing kinematic inputs.`);continue;}
    optional(a.staticCamberDeg,45,`${name} static camber`);optional(a.staticToeInDeg,45,`${name} static toe-in`);
    if (a.camberShim !== undefined) {
      const shim = a.camberShim;
      if (!record(shim) || typeof shim.enabled !== 'boolean') {
        errors.push(`${name}: invalid camber shim settings.`);
      } else {
        if (shim.enabled && axles && axles[name]?.topology !== 'double-wishbone')
          errors.push(`${name}: the upper ball-joint shim requires a double wishbone.`);
        for (const [key,label] of [['referenceThicknessMm','reference'],['fittedThicknessMm','fitted']]) {
          const v=shim[key];
          if (!(v===null && !shim.enabled) && !(Number.isFinite(v) && v>=0))
            errors.push(`${name}: enter a nonnegative ${label} shim thickness in mm.`);
        }
        const n=shim.faceNormal;
        if (!Array.isArray(n) || n.length!==3 || n.some(v=>!(Number.isFinite(v) || v===null && !shim.enabled))
            || shim.enabled && !n.some(v=>v!==0))
          errors.push(`${name}: enter a nonzero face normal from the upper block toward the upright.`);
      }
    }
    for (const key of ['damperMinLengthMm', 'damperMaxLengthMm']) {
      const limit = a[key];
      if (limit != null && (!Number.isFinite(limit) || limit <= 0))
        errors.push(`${name} measured damper lengths must be positive millimeters or blank.`);
    }
    if (Number.isFinite(a.damperMinLengthMm) && Number.isFinite(a.damperMaxLengthMm) && a.damperMinLengthMm > a.damperMaxLengthMm)
      errors.push(`${name} minimum damper eye-to-eye length exceeds its maximum.`);
    for(const key of ['brakeReaction','driveReaction'])if(a[key]!=null&&!['upright','chassis'].includes(a[key]))errors.push(`${name}: invalid ${key}.`);
    if(a.arbModel!=null&&a.arbModel!=='straight-transverse')errors.push(`${name}: invalid ARB model.`);
    if(a.arbAttachment!=null&&!['upright','upper-wishbone','lower-wishbone','rocker'].includes(a.arbAttachment))errors.push(`${name}: invalid ARB pickup attachment.`);
    if(!Array.isArray(a.rockerAxis)||a.rockerAxis.length!==3)errors.push(`${name}: rocker axis needs three direction components.`);
    else {
      a.rockerAxis.forEach(v=>optional(v,10000,`${name} rocker-axis component`));
      if(a.rockerAxis.every(v => v === 0))errors.push(`${name}: rocker axis cannot be a zero vector.`);
    }
  }
  return errors;
}
