set title 'Lidar Noktalari ve Bulunan Dogrular'
set xlabel 'X (metre)'
set ylabel 'Y (metre)'
set grid
set size ratio -1
set key outside right

# Eksen ayarlarını genişlet
set xrange [-20:20]
set yrange [-20:20]

# Robot konumu label
set label 100 "ROBOT" at 0.5,0.8 textcolor rgb "green" font ",10" front

plot 'unused_points.txt' using 1:2 with points pt 7 ps 0.4 lc rgb 'gray' title 'Kullanilmayan Noktalar', \
     'points_plot.txt' using 1:2 with points pt 7 ps 0.5 lc rgb 'blue' title 'Kullanilan Noktalar', \
     'lines_plot.txt' using 1:2 with lines lw 2 lc rgb 'red' title 'RANSAC Dogrular', \
     'line_labels.txt' using 1:2:3 with labels font ",10" textcolor rgb "red" offset 0,0.5 notitle, \
     'intersections.txt' every ::0 using 1:2 with points pt 5 ps 1.5 lc rgb 'orange' title 'Kesisim Noktalari', \
     'intersections.txt' every ::0 using 1:2:(sprintf("%.1fm", $4)) with labels offset 1.5,0 font ",8" textcolor rgb "purple" notitle, \
     'intersections.txt' every ::0 using 1:2:(sprintf("D%d-D%d: %.0f°", $5, $6, $3)) with labels offset 1.5,-0.8 font ",7" textcolor rgb "brown" notitle, \
     '-' using 1:2 with points pt 7 ps 2 lc rgb 'green' title 'Robot (0,0)'
0 0
e

pause -1 "Kapatmak icin Enter'a basin..."