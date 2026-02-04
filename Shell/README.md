# Comment faire un shell executable via .desktop

Avant de s'amuser à en créer .desktop sur le bureau, on va déjà comprendre pourquoi on créer ces fichiers. 
Pour lancer le workspace, il faut executer plusieurs commande. il faut faciliter le lancement via un fichier script Shell .sh. Cependant, si on double clique sur l'écran pour lancer le fichier Shell .sh, il ne va pas s'executer mais s'ouvrir pour modifier le contenue. Cela ne réalise donc pas ce qu'on veut. Il faut donc créer un fichier .desktop afin de pouvoir lancer le fichier Shell .sh.

```
[Desktop Entry]
Name=<Name>
Comment=<Commentaire>
Exec=<Path>
Terminal=True
Type=Application
```

`<Name>`  -> Le nom du fichier ainsi que du script, il faut qu'il soit court mais simple à comprendre <br>
`<Commentaire>` -> Commentaire afin de décrire quel script va être executer par la suite. <br>
`<Path>` -> Le chemin d'accès du script Shell .sh qui va être executer

Ensuite il faut executer les deux comamnde suivant dans le terminale.
- `chmod +x <Shell Path>`
- `chmod +x <Desktop Path>`

Enfin il faut faire clique droit sur le .desktop et `Allow executable` ou `Autoriser l'éxecution` en français.

Le fichier est désormais prêt à l'utilisation.



