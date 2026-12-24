import {get} from '@vercel/blob';

// Public viewer, private storage. Only this fixed runtime is served.
export async function GET(request) {
  const headers=new Headers({
    'Cache-Control':'private, no-store',
    'Cross-Origin-Resource-Policy':'same-origin',
    'X-Content-Type-Options':'nosniff'
  });
  const empty=status=>new Response(null,{status,headers});
  if (request.headers.get('sec-fetch-site')==='cross-site') return empty(403);
  try {
    const result=await get('skater/si-v1.sk8rig',{access:'private',abortSignal:request.signal});
    if (!result?.stream) return empty(404);
    headers.set('Content-Type','application/octet-stream');
    return new Response(result.stream,{headers});
  } catch {
    return empty(502);
  }
}
