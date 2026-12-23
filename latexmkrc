# Ignoră în calculul hash-ului main.aux liniile necritice scrise de KOMA-Script
# (scr@dte@*@lastmaxnumwidth și \@abspage@last) care altfel declanșează o a 3-a
# trecere pdflatex identică cu trecerea 2, permițând compilarea curată în 2 treceri
# cu cod de ieșire 0 (sub limita de 10 s a planului gratuit Overleaf).
$hash_calc_ignore_pattern{'aux'} = '^(\\\\global\\\\@namedef\\{scr@dte@|\\\\gdef \\\\@abspage@last\\{)';
