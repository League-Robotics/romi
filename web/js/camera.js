// Camera viewer state: shows /camera.mjpg, or a visible "no camera" state when
// the stream fails to load. `img` is any object with src/onload/onerror.
export function watchCamera(img, onChange, { url = '/camera.mjpg' } = {}) {
  let state = 'loading';
  const set = (s) => { if (s !== state) { state = s; onChange(s); } };
  img.onload = () => set('live');
  img.onerror = () => set('no-camera');
  onChange(state);
  img.src = url;
  return {
    get state() { return state; },
    retry() { set('loading'); img.src = `${url}?t=${Date.now()}`; },
  };
}
