import { createHash } from 'node:crypto';
import { mkdir, readFile, writeFile } from 'node:fs/promises';
import { dirname, join } from 'node:path';
import { unzipSync } from 'fflate';

const file=process.argv[2];
if (!file) throw new Error('Usage: npm run skater -- "path/to/model.zip" (see SKATER.md)');
const zip=await readFile(file);
// Only unpack this exact author archive, including its original usage terms.
if (createHash('sha256').update(zip).digest('hex')!=='b91c996ff7b482ec1d18fda34c980992479fa7b89c8d08e5e8767625f05bce52') {
  throw new Error('Unexpected model archive. See SKATER.md for the source and version.');
}
for (const [name,data] of Object.entries(unzipSync(zip))) {
  if (name.endsWith('/')) continue;
  // The PMX filename uses GBK rather than UTF-8 in the ZIP directory.
  const dest=join('.skater',name.endsWith('.pmx') ? '祀.pmx' : name);
  await mkdir(dirname(dest),{recursive:true});
  await writeFile(dest,data);
}
console.log('Installed 祀 by 茶叶味香皂 in .skater/ for local use. See .skater/ReadMe.txt.');
