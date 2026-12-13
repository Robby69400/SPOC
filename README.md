# Télécharger sur Telegram :
<h2><a href="[https://t.me/k5robby69](https://t.me/k5robby69)">🗲 Telegram </a></h2>

# Documentation Firmware Robzyl K5 (V1)

## Les modes VFO et Mémoire

Ces modes sont accessibles alternativement par un appui long sur la touche 3. Sur ces écrans, les touches 4/5/6/0 en appui long permettent de régler BANDWIDTH/STEP/POWER/MODULATION. Le menu en touche M donne également accès à tous ces paramètres. En réception, il apparaît un minuteur de temps d'écoute.

### VFO MODE

<img width="512" height="320" alt="2-VFO" src="https://github.com/user-attachments/assets/b22aa54a-6bd5-4d00-9600-564f20f88325" />

Le mode simple VFO permet de saisir librement une fréquence. En réception, il apparaît à l'écran la valeur d'AFC (info de décalage de fréquence), la valeur du S-mètre et la puissance du signal en dBm.

### MR MODE (Mémoires)

<img width="512" height="320" alt="1-MR" src="https://github.com/user-attachments/assets/069a11e4-e81d-4670-9d12-cf08a2ac43df" />

Cet autre mode permet de naviguer dans la banque des 200 mémoires nommées du K5 8K (ou 999 pour le K5 512K). Cette banque est à préparer et à injecter dans la radio depuis Chirp (driver 8k ou 512k). En réception, il apparaît à l'écran la valeur du S-mètre et la puissance du signal en dBm.

## Décodage POCSAG

Depuis le mode VFO/MR, F+7, F+8 ou F+9 lance le même scan POCSAG. Le scan parcourt toutes les fréquences valides enregistrées dans les canaux mémoire, sans tenir compte des scanlists. Le débit POCSAG (512 ou 1200 bauds) est détecté automatiquement. La touche 6 active ou désactive le mode Alpha Mike pour les fréquences de 173 à 174 MHz. L’entrée audio POCSAG doit être raccordée à PA8/ADC_CH3 depuis la sortie discriminateur BF du BK4819, avec couplage et polarisation garantissant une tension comprise entre 0 et 3,3 V. PA8 est temporairement configurée en ADC pendant le scan puis restaurée en UART RX; les mesures batterie sur ADC_CH4/ADC_CH9 restent disponibles.

Les messages et leur historique sont volatils : ils restent disponibles en RAM pendant l’exécution du scan, avec un tampon de texte de 4 Ko, au plus 32 entrées et moins de 8 Ko de données statiques POCSAG au total. Ils sont effacés à la sortie ou au redémarrage. Les touches Haut/Bas parcourent l’historique, 1 active/désactive l’audio, 2 efface l’historique RAM, 4 bascule le filtre, * change l’affichage et Exit revient au scan puis quitte. La radio FM sur BK1080 reste accessible séparément.

## Puissances

* Low : puissances situées auour de 1W selon les bandes VHF ou UHF.
* Low VERSION DEV:puissance de quelques milliwatts, convient pour faire des tests de proximité entre radios.
* Mid : puissances situées entre 2 et 3W selon les bandes VHF ou UHF.
* High : puissance maximale proposée par le matériel, soit en moyenne 5W.

<h2><a href="[https://www.youtube.com/@robby_69400](https://www.youtube.com/@robby_69400)" rel="nofollow">🗲 Youtube</a></h2>

### 🙏 Many thanks to Zylka, Kolyan, Iggy, Toni, Yves and Francois
