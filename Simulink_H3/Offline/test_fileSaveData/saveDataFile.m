% Este script se ejecuta tras terminar la ejecución del modelo simulink
% para almacenar el resultado en un fichero de estructura conocida.
% Solicita al usuario nombre y ubicación del fichero

load('tempDataFile.mat');

%Pide nombre y localizacion para guardar los datos
[nombreFicheroDatosSalida, pathFicheroDatosSalida] = uiputfile('*.mat', 'Guardar variable de salida');

if(nombreFicheroDatosSalida~=0) %Si se ha introducido nombre válido del fichero de salida
    nameFields=fieldnames(data); %Nombre de los campos a utilizar en la variable

    %Vector de tiempos
    auxData.time=data.(nameFields{1}).Time;
    
    for i=1:length(nameFields)
        auxData.(nameFields{i})=data.(nameFields{i}).Data;
    end

    clear data

    data=auxData;

    save(strcat(pathFicheroDatosSalida, nombreFicheroDatosSalida), "data");
end
clear
