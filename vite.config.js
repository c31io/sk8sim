import sirv from 'sirv';

// Dev serves the installed directory directly. Mount the same URL in
// preview without copying the author's assets into the distributable build.
export default {
  plugins:[{
    name:'local-skater',
    configurePreviewServer(server) {
      server.middlewares.use('/.skater',sirv('.skater',{dev:true}));
    },
  }],
};
