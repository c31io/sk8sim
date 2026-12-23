import sirv from 'sirv';

// The author permits personal display, not redistribution. Keep the model
// outside public/ so a static build never includes the PMX or its textures.
function localModel(server) {
  server.middlewares.use('/_skater',sirv('.skater',{dev:true}));
}

export default {
  plugins:[{name:'local-skater',configureServer:localModel,configurePreviewServer:localModel}],
};
