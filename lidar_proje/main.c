#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#include <math.h>
#include <string.h>
#include "geometry.h"
#include "toml_reader.h"

#define MAX_POINTS 10000
#define RANSAC_THRESHOLD 0.08
#define MAX_RANSAC_ITERATIONS 10000
#define MIN_INLIERS 8

const char* url_list[] = {
    "http://abilgisayar.kocaeli.edu.tr/lidar1.toml",
    "http://abilgisayar.kocaeli.edu.tr/lidar2.toml", 
    "http://abilgisayar.kocaeli.edu.tr/lidar3.toml",
    "http://abilgisayar.kocaeli.edu.tr/lidar4.toml",
    "http://abilgisayar.kocaeli.edu.tr/lidar5.toml",
    "https://raw.githubusercontent.com/Tavsanlili/lidar-test-data/refs/heads/main/deepseek_toml_20251029_7d2cba.txt"
};

const char* url_descriptions[] = {
    "Kocaeli Universitesi - LIDAR Veri 1",
    "Kocaeli Universitesi - LIDAR Veri 2", 
    "Kocaeli Universitesi - LIDAR Veri 3",
    "Kocaeli Universitesi - LIDAR Veri 4",
    "Kocaeli Universitesi - LIDAR Veri 5",
    "GitHub Test Verisi - Tavsanlili"
};


int find_lines_with_ransac(Point* points, int numberOfPoints, float threshold, Line* lines, int maxLines);
void analyze_line_intersections(Line* lines, int lineCount, Point* points, int pointCount);
void plot_results(Point* points, int pointCount, Line* lines, int lineCount);
void show_menu();
int get_user_choice();

int main(int argc, char *argv[]) 
{
    Point points[MAX_POINTS];  
    int numberOfPoints = 0;
    char selected_url[512];

    
    if (argc >= 2) 
    {
    
        numberOfPoints = read_toml_and_convert_to_points(argv[1], points, MAX_POINTS);
    }
    else
    {
    
        show_menu();
        int choice = get_user_choice();
        
        if (choice >= 1 && choice <= 6) {
            strcpy(selected_url, url_list[choice - 1]);
            printf("\n=== SECIM YAPILDI ===\n");
            printf("Secilen: %d - %s\n", choice, url_descriptions[choice - 1]);
            printf("URL: %s\n", selected_url);
            printf("Indirme baslatiliyor...\n\n");
            
            numberOfPoints = read_toml_and_convert_to_points(selected_url, points, MAX_POINTS);
        } else {
            printf("Gecersiz secim! Program sonlandiriliyor.\n");
            return 1;
        }
    }
    
    if(numberOfPoints <= 0)  //Nokta var mı kontrolü:
    {
        printf("Hic nokta okunamadi.\n");
        return 1;
    }
    
    Line lines[10];
    int foundLines = find_lines_with_ransac(points, numberOfPoints, RANSAC_THRESHOLD, lines, 10);

    if(foundLines>0)
    {
       analyze_line_intersections(lines, foundLines, points, numberOfPoints);
    }
    plot_results(points, numberOfPoints, lines, foundLines);
    return 0;
}

void show_menu() {
    printf("\n");
    printf("=== LIDAR VERI ANALIZ SISTEMI ===\n");
    printf("Hangi LIDAR verisini indirmek istiyorsunuz?\n\n");
    printf("1. %s\n", url_descriptions[0]);
    printf("2. %s\n", url_descriptions[1]);
    printf("3. %s\n", url_descriptions[2]);
    printf("4. %s\n", url_descriptions[3]);
    printf("5. %s\n", url_descriptions[4]);
    printf("6. %s\n", url_descriptions[5]);
    printf("=================================\n");
}

int get_user_choice() {
    int choice;
    printf("Seciminiz (1-6): ");
    
    if (scanf("%d", &choice) != 1) {
        while (getchar() != '\n');
        return -1;
    }
    while (getchar() != '\n');
    
    return choice;
}

int find_lines_with_ransac(Point* points, int numberOfPoints, float threshold, Line* lines, int maxLines)  //RANSAC ile doğruları çizme fonksiyonu:
{
    srand(time(NULL));  //Rastgele noktalar 
    int lineCount = 0;

    int* used = (int*)calloc(numberOfPoints, sizeof(int));
    if (used == NULL) return 0;

    for(int iteration = 0; iteration < MAX_RANSAC_ITERATIONS && lineCount < maxLines; iteration++)
    {
        int availablePoints = 0;
        for (int i = 0; i < numberOfPoints; i++)
        {
            if (!used[i]) availablePoints++;
        }

        if (availablePoints < MIN_INLIERS) break;
        
        int i1, i2;
    do {
        i1 = rand() % numberOfPoints;
        i2 = rand() % numberOfPoints;
    } while (i1 == i2 || used[i1] || used[i2]);

        

        if(i1 == i2 || used[i1] || used[i2]) continue;  //Kullanılmış noktaları kontrol et

        Point p1 = points[i1];
        Point p2 = points[i2];

        // İki nokta arası mesafe kontrolü
        float pointDistance = sqrt(pow(p2.x - p1.x, 2) + pow(p2.y - p1.y, 2));
        if (pointDistance > 0.08f) {  // Noktalar çok uzaksa atla
            continue;
}

        Line candidate = line_from_points(p1, p2);

        int inlierIndices[MAX_POINTS];
        int inlierCount = 0;
        for (int i = 0; i < numberOfPoints; i++)
        {
            if(!used[i])
            {
                float distance = point_to_line_distance(points[i], candidate);
                if (distance < threshold)
                {
                    inlierIndices[inlierCount] = i;  // İndeksi kaydet!
                    inlierCount++;
                }
            }
        }

        if (inlierCount >= MIN_INLIERS) 
        {
            lines[lineCount] = candidate;
            
            // Kullanılan noktaları işaretle
            for (int k = 0; k < inlierCount; k++)
            {
                used[inlierIndices[k]] = 1;
            }
            
            printf("Dogru %d: %d nokta ile bulundu (a=%.3f, b=%.3f, c=%.3f)\n", 
                   lineCount + 1, inlierCount, candidate.a, candidate.b, candidate.c);
            
            lineCount++;
        }
    }
    free(used);
    return lineCount;
}

void analyze_line_intersections(Line* lines, int lineCount, Point* points, int pointCount)
{   
    int totalIntersections = 0;
    int validAngleIntersections = 0;
    
    for (int i = 0; i < lineCount; i++)
    {
        for (int j = i + 1; j < lineCount; j++)
        {
            int valid = 0;
            Point inter = intersection(lines[i], lines[j], &valid);
            
            if (valid)
            {
                totalIntersections++;
                float angle = angle_between_lines(lines[i], lines[j]);
                
                printf("Dogru %d ve Dogru %d:\n", i+1, j+1);
                printf("  Kesisim noktasi: (%.2f, %.2f)\n", inter.x, inter.y);
                printf("  Aci: %.2f derece\n", angle);
                
                if (angle > 60.0f)
                {
                    validAngleIntersections++;
                    float dist = distance_origin(inter);
                    printf("Aci 60'TAN BUYUK! Robota uzaklik: %.2f metre\n", dist);
                }
                else
                {
                    printf("Aci 60'tan kucuk, gecildi.\n");
                }
                printf("\n");
            }
        }
    }
    printf("Toplam kesisim: %d\n", totalIntersections);
    printf("60 dereceden buyuk aci ile kesisim: %d\n", validAngleIntersections);
    
    if (validAngleIntersections == 0)
    {
        printf("\n! UYARI: 60 dereceden buyuk acili kesisim bulunamadi.\n");
    }
}

void plot_results(Point* points, int pointCount, Line* lines, int lineCount)
{
    int* used = (int*)calloc(pointCount, sizeof(int));
    if (used == NULL) return;
    
    for (int i = 0; i < lineCount; i++) 
    {
        for (int j = 0; j < pointCount; j++)
        {
            float dist = point_to_line_distance(points[j], lines[i]);
            if (dist < RANSAC_THRESHOLD)
            {
                used[j] = 1;
            }
        }
    }

    // Nokta dosyası oluştur
    FILE* pointFile = fopen("points_plot.txt", "w");
    if (pointFile == NULL) return;
    
    for (int i = 0; i < pointCount; i++) 
    {
         if (used[i])
        fprintf(pointFile, "%.3f %.3f\n", points[i].x, points[i].y);
    }
    fclose(pointFile);

    FILE* unusedFile = fopen("unused_points.txt", "w");
    if (unusedFile != NULL) {
        for (int i = 0; i < pointCount; i++) 
        {
            if (!used[i]) {
                fprintf(unusedFile, "%.3f %.3f\n", points[i].x, points[i].y);
            }
        }
        fclose(unusedFile);
    }
    free(used);

    // Doğru dosyası oluştur - Her doğruya label ekle
    FILE* lineFile = fopen("lines_plot.txt", "w");
    FILE* lineLabelFile = fopen("line_labels.txt", "w");
    if (lineFile == NULL || lineLabelFile == NULL) return;
    
    for (int i = 0; i < lineCount; i++) 
    {
        float minX = 1000, maxX = -1000;
        float minY = 1000, maxY = -1000;
        
        // Bu doğruya yakın noktaları bul
        for (int j = 0; j < pointCount; j++)
        {
            float dist = point_to_line_distance(points[j], lines[i]);
            if (dist < RANSAC_THRESHOLD)
            {
                if (points[j].x < minX) minX = points[j].x;
                if (points[j].x > maxX) maxX = points[j].x;
                if (points[j].y < minY) minY = points[j].y;
                if (points[j].y > maxY) maxY = points[j].y;
            }
        }
        
        float padding = 0.3f;
        minX -= padding; maxX += padding;
        
        if (lines[i].b != 0)
        {
            float y1 = -(lines[i].a * minX + lines[i].c) / lines[i].b;
            float y2 = -(lines[i].a * maxX + lines[i].c) / lines[i].b;
            fprintf(lineFile, "%.3f %.3f\n%.3f %.3f\n\n", minX, y1, maxX, y2);
            
            // Label için orta noktayı kaydet
            float midX = (minX + maxX) / 2.0f;
            float midY = (y1 + y2) / 2.0f;
            fprintf(lineLabelFile, "%.3f %.3f D%d\n", midX, midY, i+1);
        }
        else
        {
            float x = -lines[i].c / lines[i].a;
            fprintf(lineFile, "%.3f %.3f\n%.3f %.3f\n\n", x, minY, x, maxY);
            
            float midY = (minY + maxY) / 2.0f;
            fprintf(lineLabelFile, "%.3f %.3f D%d\n", x, midY, i+1);
        }
    }
    fclose(lineFile);
    fclose(lineLabelFile);

    // Kesişim noktalarını ve bilgilerini dosyaya yaz
    FILE* intersectionFile = fopen("intersections.txt", "w");
    if (intersectionFile == NULL) return;
    
    int validCount = 0;
    
    for (int i = 0; i < lineCount; i++)
    {
        for (int j = i + 1; j < lineCount; j++)
        {
            int valid = 0;
            Point inter = intersection(lines[i], lines[j], &valid);
            
            if (valid)
            {
                float angle = angle_between_lines(lines[i], lines[j]);
                
                if (angle > 60.0f)
                {
                    // Kesişim noktası her iki doğrunun noktalarına yakın mı bak
                    int close1 = 0, close2 = 0;
                    
                    for (int k = 0; k < pointCount; k++)
                    {
                        float dist1 = point_to_line_distance(points[k], lines[i]);
                        float dist2 = point_to_line_distance(points[k], lines[j]);
                        
                        // Eğer nokta doğru 1'e yakınsa ve kesişime yakınsa
                        if (dist1 < 0.5f)
                        {
                            float distToInter = sqrt(pow(points[k].x - inter.x, 2) + 
                                                    pow(points[k].y - inter.y, 2));
                            if (distToInter < 2.0f) close1 = 1;
                        }
                        
                        // Eğer nokta doğru 2'ye yakınsa ve kesişime yakınsa
                        if (dist2 < 0.5f)
                        {
                            float distToInter = sqrt(pow(points[k].x - inter.x, 2) + 
                                                    pow(points[k].y - inter.y, 2));
                            if (distToInter < 2.0f) close2 = 1;
                        }
                    }
                    
                    // Her iki doğru için de kesişime yakın noktalar varsa
                    if (close1 && close2)
                    {
                        float dist = distance_origin(inter);
                        fprintf(intersectionFile, "%.3f %.3f %.1f %.2f %d %d\n", 
                                inter.x, inter.y, angle, dist, i+1, j+1);
                        
                        printf("D%d ve D%d: Kesisim (%.2f, %.2f), Aci: %.1f°, Mesafe: %.2fm\n",
                               i+1, j+1, inter.x, inter.y, angle, dist);
                        validCount++;
                    }
                }
            }
        }
    }
    
    fclose(intersectionFile);


    printf("\nGrafik olusturuluyor...\n");
    #ifdef _WIN32
        system("gnuplot -persist script.plt");
    #else
        system("gnuplot -persist script.plt &");
    #endif
}