#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <math.h>
#include <curl/curl.h>
#include "toml_reader.h"

typedef struct {
    long timestamp;
    char frame_id[100];
    double angle_min;
    double angle_max;
    double angle_increment;
    double range_min;
    double range_max;
    double *ranges;
    int ranges_count;
    Point *points;
    int points_count;
} lidardata;

char* trim(char *str) {
    char *end;
    while(isspace((unsigned char)*str)) str++;
    if(*str == 0) return str;
    end = str + strlen(str) - 1;
    while(end > str && isspace((unsigned char)*end)) end--;
    end[1] = '\0';
    return str;
}

void tirnak_kaldir(char *str) {
    int len = strlen(str);
    if (len >= 2 && str[0] == '"' && str[len-1] == '"') {
        memmove(str, str + 1, len - 2);
        str[len - 2] = '\0';
    }
}

int is_nan_value(double value) {
    if (value != value) return 1;
    if (value < 0) return 1;
    if (isinf(value)) return 1;
    return 0;
}

int parse_dizi(FILE *file, double **dizi, char *first_line) {
    int kapasite = 1000;
    int count = 0;
    *dizi = (double*)malloc(kapasite * sizeof(double));
    if(!(*dizi)) return 0;
    
    char line[8192];
    int in_array = 0;
    int processing_first_line = 1;
    
    
    if (first_line != NULL) {
        char *trimmed_first = trim(first_line);
        
        
        char *start = strchr(trimmed_first, '[');
        if (start) {
            in_array = 1;
            start++; // '[' karakterinden sonrası
            
           
            char *end = strchr(start, ']');
            if (end) {
                *end = '\0';
                in_array = 0; 
            }
            
            // İlk satırdaki değerleri parse et
            char *token = strtok(start, ",");
            while (token != NULL) {
                char *clean_token = trim(token);
                if (strlen(clean_token) > 0) {
                    if (count >= kapasite) {
                        kapasite *= 2;
                        double *temp = realloc(*dizi, kapasite * sizeof(double));
                        if(!temp) {
                            free(*dizi);
                            *dizi = NULL;
                            return 0;
                        }
                        *dizi = temp;
                    }
                    (*dizi)[count++] = atof(clean_token);
                }
                token = strtok(NULL, ",");
            }
        }
        processing_first_line = 0;
    }
    
    
    while (fgets(line, sizeof(line), file)) {
        char *trimmed = trim(line);
        
        if (strlen(trimmed) == 0) continue; 
        
        // ] karakterini ara (dizi sonu)
        if (strchr(trimmed, ']')) {
            in_array = 0;
            break;
        }
        
        // Satırdaki değerleri parse et
        char *token = strtok(trimmed, ",");
        while (token != NULL) {
            char *clean_token = trim(token);
            if (strlen(clean_token) > 0) {
                if (count >= kapasite) {
                    kapasite *= 2;
                    double *temp = realloc(*dizi, kapasite * sizeof(double));
                    if(!temp) {
                        free(*dizi);
                        *dizi = NULL;
                        return 0;
                    }
                    *dizi = temp;
                }
                (*dizi)[count++] = atof(clean_token);
            }
            token = strtok(NULL, ",");
        }
    }
    
    return count;
}

size_t write_callback(void *contents, size_t size, size_t nmemb, void *userp) {
    size_t realsize = size * nmemb;
    FILE *fp = (FILE *)userp;
    fwrite(contents, size, nmemb, fp);
    return realsize;
}

int parse_toml(const char *dosyaAdi, lidardata *data) {
    FILE *file = fopen(dosyaAdi, "r");
    if(!file) {
        printf("Dosya acilamadi: %s\n", dosyaAdi);
        return 0;
    }
    
    char line[8192];
    data->ranges = NULL;
    data->ranges_count = 0;
    data->points = NULL;
    data->points_count = 0;

    while (fgets(line, sizeof(line), file)) {
        char *trimmed = trim(line);
        if (trimmed[0] == '\0') continue;
        
        
        if (strcmp(trimmed, "[header]") == 0) {
            continue;
        }
        
        char *equals = strchr(trimmed, '=');
        if (equals) {
            *equals = '\0';
            char *key = trim(trimmed);
            char *value = trim(equals + 1);
            
            if (strcmp(key, "timestamp") == 0) {
                data->timestamp = atol(value);
            }
            else if (strcmp(key, "frame_id") == 0) {
                tirnak_kaldir(value);
                strcpy(data->frame_id, value);
            }
            else if (strcmp(key, "angle_min") == 0) {
                data->angle_min = atof(value);
            }
            else if (strcmp(key, "angle_max") == 0) {
                data->angle_max = atof(value);
            }
            else if (strcmp(key, "angle_increment") == 0) {
                data->angle_increment = atof(value);
            }
            else if (strcmp(key, "range_min") == 0) {
                data->range_min = atof(value);
            }
            else if (strcmp(key, "range_max") == 0) {
                data->range_max = atof(value);
            }
            else if (strcmp(key, "ranges") == 0) {
                
                long current_pos = ftell(file);
                data->ranges_count = parse_dizi(file, &(data->ranges), value);
                fseek(file, current_pos, SEEK_SET); // Pozisyonu geri al
                
                if (data->ranges_count > 0) {
                    printf("ranges okundu: %d deger\n", data->ranges_count);
                }
            }
        }
    }
    fclose(file);
    
    if (data->ranges_count == 0) {
        printf("ranges verisi bulunamadi veya bos!\n");
        return 0;
    }
    
    return 1;
}

void filtre_ve_donusum(lidardata *data) {
    if (!data->ranges || data->ranges_count == 0) {
        printf("ranges verisi bulunamadi!\n");
        return;
    }
    
    Point *temp_points = (Point*)malloc(data->ranges_count * sizeof(Point));
    if (!temp_points) {
        printf("Bellek ayrilamadi!\n");
        return;
    }
    
    int valid_count = 0;

    for (int i = 0; i < data->ranges_count; i++) {
        double range = data->ranges[i];
        
        if(is_nan_value(range)) continue;
        if(range < data->range_min) continue;
        if(range > data->range_max) continue;

        double angle = data->angle_min + (i * data->angle_increment);
        temp_points[valid_count].x = (float)(range * cos(angle));
        temp_points[valid_count].y = (float)(range * sin(angle));
        valid_count++;
    }

    data->points = (Point*)malloc(valid_count * sizeof(Point));
    if(!data->points) {
        printf("Bellek ayrilamadi!\n");
        free(temp_points);
        return;
    }
    
    memcpy(data->points, temp_points, valid_count * sizeof(Point));
    data->points_count = valid_count;
    free(temp_points);
    
    printf("Filtreleme tamam: %d gecerli nokta\n", valid_count);
}

void lidar_data_temizle(lidardata *data) {
    if (data->ranges) {
        free(data->ranges);
        data->ranges = NULL;
    }
    if (data->points) {
        free(data->points);
        data->points = NULL;
    }
}

int read_toml_and_convert_to_points(const char* filename, Point* points, int maxPoints) {
    lidardata data;
    
    int is_temp = 0;
    char temp_filename[] = "temp_lidar_data.toml";
    char *actual_filename = (char*)filename;
    
    if (strstr(filename, "http://") || strstr(filename, "https://")) {
        printf("URL indiriliyor: %s\n", filename);
        
        FILE *fp = fopen(temp_filename, "wb");
        if (!fp) {
            printf("Gecici dosya olusturulamadi!\n");
            return -1;
        }
        
        CURL *curl = curl_easy_init();
        if (curl) {
            curl_easy_setopt(curl, CURLOPT_URL, filename);
            curl_easy_setopt(curl, CURLOPT_WRITEFUNCTION, write_callback);
            curl_easy_setopt(curl, CURLOPT_WRITEDATA, fp);
            curl_easy_setopt(curl, CURLOPT_FOLLOWLOCATION, 1L);
            curl_easy_setopt(curl, CURLOPT_USERAGENT, "libcurl-agent/1.0");
            
            CURLcode res = curl_easy_perform(curl);
            if (res != CURLE_OK) {
                printf("Indirme basarisiz: %s\n", curl_easy_strerror(res));
                fclose(fp);
                curl_easy_cleanup(curl);
                remove(temp_filename);
                return -1;
            }
            
            curl_easy_cleanup(curl);
        }
        fclose(fp);
        actual_filename = temp_filename;
        is_temp = 1;
        printf("Indirme tamamlandi\n");
    }
    
    if (!parse_toml(actual_filename, &data)) {
        printf("TOML parsing basarisiz!\n");
        return -1;
    }
    
    filtre_ve_donusum(&data);
    
    if (data.points_count <= 0) {
        printf("Gecerli nokta bulunamadi!\n");
        lidar_data_temizle(&data);
        return -1;
    }
    
    int point_count = (data.points_count < maxPoints) ? data.points_count : maxPoints;
    memcpy(points, data.points, point_count * sizeof(Point));
    
    printf("Basarili: %d nokta okundu\n", point_count);
    
    lidar_data_temizle(&data);
    return point_count;
}