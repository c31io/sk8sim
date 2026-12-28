import sirv from 'sirv';
import {expressions} from './scripts/expressions.js';

function mountFace(server) {
  server.middlewares.use('/.skater/expressions.json',async (_,res,next)=>{
    try {
      const poses=await expressions();
      res.setHeader('Content-Type','application/json');
      res.end(JSON.stringify(poses));
    } catch (error) {
      next(error);
    }
  });
}

// Dev serves the installed directory directly. Mount the same URL in
// preview without copying the author's assets into the distributable build.
export default {
  plugins:[{
    name:'local-skater',
    configureServer:mountFace,
    configurePreviewServer(server) {
      mountFace(server);
      server.middlewares.use('/.skater',sirv('.skater',{dev:true}));
    },
  }],
};
