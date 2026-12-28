import sirv from 'sirv';
import {expressions} from './scripts/expressions.js';
import {readSolutions} from './scripts/solutions.js';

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

export default ({command})=>{
  // Bundle only checked commands, not the local optimization tools. In dev,
  // invalidate the module when the physics or a saved plan changes on disk.
  const solutions=()=>({
    name:'preset-solutions',
    resolveId(id) { if (id==='virtual:solutions') return '\0'+id; },
    load(id) {
      if (id!=='\0virtual:solutions') return;
      const plans=readSolutions({required:command==='build',watch:path=>this.addWatchFile(path)});
      return `export default ${JSON.stringify(plans)};`;
    }
  });
  return {
    worker:{plugins:()=>[solutions()]},
    plugins:[solutions(),{
      name:'local-skater',
      configureServer:mountFace,
      // Preview the installed rig without copying it into the build.
      configurePreviewServer(server) {
        mountFace(server);
        server.middlewares.use('/.skater',sirv('.skater',{dev:true}));
      },
    }],
  };
};
