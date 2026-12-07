// Les laboratoires de GEN6323 ont rejoint le Mobile Robotics eLab (https://sberkane.github.io/mobile-robotics-elab).
// Chaque page de ce site renvoie vers la page correspondante de l'eLab, mais seulement une fois celle-ci en ligne :
// tant que l'eLab n'est pas publié, ou dans une copie locale ouverte sans serveur, la page reste celle d'ici.
// versElab({ '': cible par défaut, fragment: cible, ... }) ; une cible est un chemin dans l'eLab, avec #mission au besoin.
function versElab(cibles) {
  if (!/^https?:$/.test(location.protocol) || !window.fetch) return;
  var cle = decodeURIComponent(location.hash.slice(1));
  var cible = (cibles.hasOwnProperty(cle) ? cibles[cle] : cibles['']).split('#');
  var page = '/mobile-robotics-elab/' + cible[0];
  fetch(page, { method: 'HEAD', cache: 'no-store' })
    .then(function (r) { if (r.ok) location.replace(page + '?lang=fr' + (cible[1] ? '#' + cible[1] : '')); })
    .catch(function () {});
}
