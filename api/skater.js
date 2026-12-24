import {get} from '@vercel/blob';
import {rigFile,rigVersion} from '../src/rig-version.js';

// Public viewer, private storage. Only this fixed runtime is served.
export async function GET(request) {
  const headers=new Headers({
    'Cache-Control':'private, no-store',
    'Cross-Origin-Resource-Policy':'same-origin',
    'X-Content-Type-Options':'nosniff'
  });
  const empty=status=>new Response(null,{status,headers});
  if (request.headers.get('sec-fetch-site')==='cross-site') return empty(403);
  const version=new URL(request.url).searchParams.get('v');
  if (version!==null && version!==String(rigVersion)) return empty(404);
  try {
    const result=await get('skater/'+rigFile,{access:'private',abortSignal:request.signal});
    if (!result?.stream) return empty(404);
    // Older clients request the unversioned URL. Never pin it or an error.
    if (version) headers.set('Cache-Control','private, max-age=31536000, immutable');
    headers.set('Content-Type','application/octet-stream');
    return new Response(result.stream,{headers});
  } catch {
    return empty(502);
  }
}
