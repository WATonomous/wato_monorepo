// Only the data used for presentation crosses this boundary. Replaying a
// file must never inject a command, change the server, or fetch asset URLs.
function bounded(n)
{
  return Number.isFinite(n) && Math.abs(n) < 1e6;
}

function vector(v, n)
{
  return Array.isArray(v) && v.length === n && v.every(bounded);
}

function checkFields(obj, keys)
{
  return obj && keys.split(' ').every((k) => bounded(obj[k]));
}

function valid(s, i, models)
{
  if (s?.tick !== i || !checkFields(s, 'x y z yaw pitch roll speed steering travel error target')) return false;
  if (
    !checkFields(s.environment, 'rain exposure visibility') || s.environment.rain < 0 || s.environment.rain > 1 ||
    s.environment.visibility < 20 || s.environment.visibility > 2000 || Math.abs(s.environment.exposure) > 2 ||
    s.environment.transition != null ||
    (Object.hasOwn(s.environment, 'twilight') &&
     (!bounded(s.environment.twilight) || s.environment.twilight < 0 || s.environment.twilight > 1)))
    return false;
  if (!Array.isArray(s.path) || !s.path.length || s.path.length > 512 || !s.path.every((p) => vector(p, 2)))
    return false;
  if ((s.obstacle != null && !bounded(s.obstacle)) || (s.predicted_range != null && !bounded(s.predicted_range)))
    return false;
  if (s.barrier && !vector(s.barrier, 6)) return false;
  if (
    s.forecast &&
    (!Array.isArray(s.forecast.cells) || s.forecast.cells.length > 4096 ||
     !s.forecast.cells.every((p) => vector(p, 3))))
    return false;
  if (
    s.signal && (!checkFields(s.signal, 'x y z yaw remaining') || !['red', 'yellow', 'green'].includes(s.signal.phase)))
    return false;
  if (typeof s.reason !== 'string' || typeof s.ended !== 'string') return false;
  if (!Array.isArray(s.actors) || s.actors.length > 32) return false;
  return s.actors.every(
    (a) => checkFields(a, 'x y z yaw length width height phase') &&
      Object.hasOwn(models, a.model || (a.kind === 'car' ? 'sedan' : a.kind)) && typeof a.id === 'string' &&
      typeof a.color === 'string' && /^#[0-9a-f]{6}$/i.test(a.color) &&
      ['pitch', 'roll', 'heave', 'cadence', 'steer'].every(
        (k) => a[k] == null || bounded(a[k]),
        ),
  );
}

export function readRecording(doc, models)
{
  if (
    doc?.version !== 1 || !Array.isArray(doc.states) || doc.states.length < 2 ||
    doc.states.length > 21600 + (doc.states.at(-1)?.ended ? 1 : 0))
    throw Error('Choose a saved WATOSim run with 2 to 21,600 ticks.');
  for (const [i, s] of doc.states.entries()) {
    if (!valid(s, i, models)) throw Error('Malformed recorded state at tick ' + i);
    delete s.cloud;
  }
  return doc.states;
}
